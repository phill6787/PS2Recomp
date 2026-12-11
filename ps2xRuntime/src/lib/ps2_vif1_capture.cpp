#include "runtime/ps2_vif1_capture.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>

namespace
{
    constexpr size_t kMaxTransfers = 32u;
    constexpr uint64_t kMaxRetainedBytes = 24ull * 1024ull * 1024ull;

    struct TransferRecord
    {
        uint64_t sequence = 0u;
        ps2x_vif1_capture::Regs regs;
        std::vector<uint8_t> data;
    };

    std::mutex g_mutex;
    std::deque<TransferRecord> g_ring;
    uint64_t g_retainedBytes = 0u;
    uint64_t g_nextSequence = 1u;
    ps2x_vif1_capture::Stats g_stats;

    namespace
    {
#pragma pack(push, 1)
        struct TransferFileHeader
        {
            char magic[8];
            uint32_t version;
            uint32_t reserved;
            uint64_t sequence;
            uint32_t regs[12];
            uint8_t row[16];
            uint8_t col[16];
            uint32_t dataSize;
            uint32_t reserved2;
        };

        struct KickFileHeader
        {
            char magic[8];
            uint32_t kickByteOffset;
            uint32_t vuDataSize;
            uint32_t reasonLength;
            uint32_t reserved;
        };
#pragma pack(pop)

        static_assert(sizeof(TransferFileHeader) == 112u, "transfer header layout");
        static_assert(sizeof(KickFileHeader) == 24u, "kick header layout");
    }

    const char *dumpDir()
    {
        static const char *const dir = []
        {
            const char *value = std::getenv("PS2X_VIF1_DUMP");
            return (value != nullptr && value[0] != '\0') ? value : nullptr;
        }();

        // Only cache a configured directory. The unit tests enable capture after
        // startup, and an earlier suite may have probed the (then unset)
        // variable; re-reading while the cache is empty keeps that late opt-in
        // working without affecting normal runs, which set it before launch.
        if (dir != nullptr)
        {
            return dir;
        }
        const char *value = std::getenv("PS2X_VIF1_DUMP");
        return (value != nullptr && value[0] != '\0') ? value : nullptr;
    }

    void fillRegs(uint32_t out[12], const ps2x_vif1_capture::Regs &regs)
    {
        out[0] = regs.base;
        out[1] = regs.ofst;
        out[2] = regs.tops;
        out[3] = regs.itop;
        out[4] = regs.top;
        out[5] = regs.itops;
        out[6] = regs.stat;
        out[7] = regs.mode;
        out[8] = regs.cycle;
        out[9] = regs.mask;
        out[10] = regs.code;
        out[11] = regs.num;
    }
}

namespace ps2x_vif1_capture
{
    bool enabled()
    {
        return dumpDir() != nullptr;
    }

    Stats stats()
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        return g_stats;
    }

    void reset()
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        g_ring.clear();
        g_retainedBytes = 0u;
        g_nextSequence = 1u;
        g_stats = {};
    }

    std::string summary()
    {
        Stats s = stats();
        char buffer[1024] = {};
        std::snprintf(
            buffer, sizeof(buffer),
            "transfers=%llu bytes=%llu processed=%llu leftover=%llu stalls=%llu "
            "unknownOps=%llu tags cnt0=%llu cnt1=%llu end=%llu next=%llu ref=%llu "
            "refs=%llu call=%llu ret=%llu "
            "qwc=%llu/%llu/%llu/%llu/%llu/%llu/%llu/%llu gif p1=%llu/%llu "
            "p2=%llu/%llu p3=%llu/%llu maxq=%llu",
            static_cast<unsigned long long>(s.transfers),
            static_cast<unsigned long long>(s.bytesRecorded),
            static_cast<unsigned long long>(s.bytesProcessed),
            static_cast<unsigned long long>(s.leftoverBytes),
            static_cast<unsigned long long>(s.stalls),
            static_cast<unsigned long long>(s.unknownOpcodes),
            static_cast<unsigned long long>(s.tags[0]), static_cast<unsigned long long>(s.tags[1]),
            static_cast<unsigned long long>(s.tags[2]), static_cast<unsigned long long>(s.tags[3]),
            static_cast<unsigned long long>(s.tags[4]),
            static_cast<unsigned long long>(s.tags[5]), static_cast<unsigned long long>(s.tags[6]),
            static_cast<unsigned long long>(s.tags[7]),
            static_cast<unsigned long long>(s.tagQwc[0]), static_cast<unsigned long long>(s.tagQwc[1]),
            static_cast<unsigned long long>(s.tagQwc[2]), static_cast<unsigned long long>(s.tagQwc[3]),
            static_cast<unsigned long long>(s.tagQwc[4]),
            static_cast<unsigned long long>(s.tagQwc[5]), static_cast<unsigned long long>(s.tagQwc[6]),
            static_cast<unsigned long long>(s.tagQwc[7]),
            static_cast<unsigned long long>(s.gifSubmits[1]), static_cast<unsigned long long>(s.gifBytes[1]),
            static_cast<unsigned long long>(s.gifSubmits[2]), static_cast<unsigned long long>(s.gifBytes[2]),
            static_cast<unsigned long long>(s.gifSubmits[3]), static_cast<unsigned long long>(s.gifBytes[3]),
            static_cast<unsigned long long>(s.gifMaxQueue));

        std::string out(buffer);
        if (s.unknownOpcodes != 0u)
        {
            out += " unknown=";
            bool first = true;
            for (uint32_t op = 0; op < 128u; ++op)
            {
                if (s.unknown[op] == 0u)
                    continue;
                char item[32] = {};
                std::snprintf(item, sizeof(item), "%s0x%02x:%llu", first ? "" : ",",
                              op, static_cast<unsigned long long>(s.unknown[op]));
                out += item;
                first = false;
            }
        }
        return out;
    }

    void recordTransfer(const Regs &regs, const uint8_t *data, uint32_t sizeBytes)
    {
        if (!enabled() || data == nullptr || sizeBytes == 0u)
            return;

        std::lock_guard<std::mutex> lock(g_mutex);
        TransferRecord record;
        record.sequence = g_nextSequence++;
        record.regs = regs;
        record.data.assign(data, data + sizeBytes);
        g_retainedBytes += record.data.size();
        g_stats.transfers += 1u;
        g_stats.bytesRecorded += record.data.size();
        g_ring.push_back(std::move(record));
        while (g_ring.size() > kMaxTransfers ||
               (g_retainedBytes > kMaxRetainedBytes && g_ring.size() > 1u))
        {
            g_retainedBytes -= g_ring.front().data.size();
            g_ring.pop_front();
        }
    }

    void recordProcessed(uint32_t sizeBytes, uint32_t leftoverBytes)
    {
        if (!enabled())
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.bytesProcessed += sizeBytes;
        g_stats.leftoverBytes += leftoverBytes;
    }

    void recordTag(uint32_t id, uint32_t qwc)
    {
        if (!enabled() || id > 7u)
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.tags[id] += 1u;
        g_stats.tagQwc[id] += qwc;
    }

    void recordStall(const char *)
    {
        if (!enabled())
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.stalls += 1u;
    }

    void recordUnknownOpcode(uint32_t opcode)
    {
        if (!enabled())
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.unknownOpcodes += 1u;
        g_stats.unknown[opcode & 0x7Fu] += 1u;
    }

    void recordGifSubmit(int pathId, uint32_t sizeBytes, size_t queueDepth)
    {
        if (!enabled() || pathId < 1 || pathId > 3)
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.gifSubmits[pathId] += 1u;
        g_stats.gifBytes[pathId] += sizeBytes;
        if (queueDepth > g_stats.gifMaxQueue)
            g_stats.gifMaxQueue = queueDepth;
    }

    void recordGifComplete(int pathId, uint32_t sizeBytes)
    {
        if (!enabled() || pathId < 1 || pathId > 3)
            return;
        std::lock_guard<std::mutex> lock(g_mutex);
        g_stats.gifCompletes[pathId] += 1u;
    }

    bool dump(const char *reason, uint32_t kickByteOffset, const uint8_t *vuData,
              uint32_t vuDataSize)
    {
        const char *dir = dumpDir();
        if (dir == nullptr)
            return false;

        std::deque<TransferRecord> records;
        Stats snapshot;
        {
            std::lock_guard<std::mutex> lock(g_mutex);
            records = g_ring;
            snapshot = g_stats;
        }

        std::error_code ec;
        std::filesystem::create_directories(dir, ec);

        uint32_t index = 0u;
        for (const TransferRecord &record : records)
        {
            char name[64] = {};
            std::snprintf(name, sizeof(name), "vif1_%03u.bin", index++);
            const std::filesystem::path path = std::filesystem::path(dir) / name;

            TransferFileHeader header = {};
            std::memcpy(header.magic, "VIF1RP01", 8u);
            header.version = 1u;
            header.sequence = record.sequence;
            fillRegs(header.regs, record.regs);
            std::memcpy(header.row, record.regs.row, 16u);
            std::memcpy(header.col, record.regs.col, 16u);
            header.dataSize = static_cast<uint32_t>(record.data.size());

            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (!out)
                continue;
            out.write(reinterpret_cast<const char *>(&header), sizeof(header));
            out.write(reinterpret_cast<const char *>(record.data.data()),
                      static_cast<std::streamsize>(record.data.size()));
        }

        {
            const std::filesystem::path path = std::filesystem::path(dir) / "kick.bin";
            const char *reasonText = (reason != nullptr) ? reason : "";
            KickFileHeader header = {};
            std::memcpy(header.magic, "VIF1KCK1", 8u);
            header.kickByteOffset = kickByteOffset;
            header.vuDataSize = vuDataSize;
            header.reasonLength = static_cast<uint32_t>(std::strlen(reasonText));
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (out)
            {
                out.write(reinterpret_cast<const char *>(&header), sizeof(header));
                out.write(reasonText, header.reasonLength);
                if (vuData != nullptr && vuDataSize != 0u)
                    out.write(reinterpret_cast<const char *>(vuData),
                              static_cast<std::streamsize>(vuDataSize));
            }
        }

        {
            const std::filesystem::path path = std::filesystem::path(dir) / "summary.txt";
            std::ofstream out(path, std::ios::trunc);
            if (out)
            {
                out << "reason: " << ((reason != nullptr) ? reason : "") << "\n";
                out << "kickByteOffset: 0x" << std::hex << kickByteOffset << std::dec << "\n";
                out << "vuDataSize: " << vuDataSize << "\n";
                out << summary() << "\n";
                out << "gifCompletes p1=" << snapshot.gifCompletes[1]
                    << " p2=" << snapshot.gifCompletes[2]
                    << " p3=" << snapshot.gifCompletes[3] << "\n";
                uint32_t i = 0u;
                for (const TransferRecord &record : records)
                {
                    char first[3 * 16 + 1] = {};
                    const uint32_t count =
                        static_cast<uint32_t>(std::min<size_t>(16u, record.data.size()));
                    for (uint32_t b = 0; b < count; ++b)
                    {
                        std::snprintf(first + b * 3, 4, "%02x ", record.data[b]);
                    }
                    out << "transfer " << i++ << " seq=" << record.sequence
                        << " size=" << record.data.size() << " first=" << first
                        << " tops=0x" << std::hex << record.regs.tops
                        << " base=0x" << record.regs.base
                        << " ofst=0x" << record.regs.ofst
                        << " itop=0x" << record.regs.itop
                        << " stat=0x" << record.regs.stat << std::dec << "\n";
                }
            }
        }

        std::fprintf(stderr, "[VIF1 capture] dumped %zu transfers to %s (%s)\n",
                     records.size(), dir, summary().c_str());
        return true;
    }

    bool loadDump(const char *dir, std::vector<TransferFile> &transfers, KickFile &kick)
    {
        transfers.clear();
        kick = KickFile{};
        if (dir == nullptr || dir[0] == '\0')
            return false;

        const std::filesystem::path root(dir);
        std::error_code ec;
        if (!std::filesystem::exists(root, ec))
            return false;

        bool any = false;
        for (uint32_t index = 0u; index < 1000u; ++index)
        {
            char name[32] = {};
            std::snprintf(name, sizeof(name), "vif1_%03u.bin", index);
            std::ifstream in(root / name, std::ios::binary);
            if (!in)
                break;

            TransferFileHeader header = {};
            in.read(reinterpret_cast<char *>(&header), sizeof(header));
            if (!in || std::memcmp(header.magic, "VIF1RP01", 8u) != 0 || header.version != 1u)
                break;

            TransferFile transfer;
            transfer.sequence = header.sequence;
            transfer.regs.base = header.regs[0];
            transfer.regs.ofst = header.regs[1];
            transfer.regs.tops = header.regs[2];
            transfer.regs.itop = header.regs[3];
            transfer.regs.top = header.regs[4];
            transfer.regs.itops = header.regs[5];
            transfer.regs.stat = header.regs[6];
            transfer.regs.mode = header.regs[7];
            transfer.regs.cycle = header.regs[8];
            transfer.regs.mask = header.regs[9];
            transfer.regs.code = header.regs[10];
            transfer.regs.num = header.regs[11];
            std::memcpy(transfer.regs.row, header.row, sizeof(header.row));
            std::memcpy(transfer.regs.col, header.col, sizeof(header.col));
            transfer.data.resize(header.dataSize);
            if (header.dataSize != 0u)
            {
                in.read(reinterpret_cast<char *>(transfer.data.data()),
                        static_cast<std::streamsize>(header.dataSize));
                if (!in)
                    break;
            }
            transfers.push_back(std::move(transfer));
            any = true;
        }

        std::ifstream in(root / "kick.bin", std::ios::binary);
        if (in)
        {
            KickFileHeader header = {};
            in.read(reinterpret_cast<char *>(&header), sizeof(header));
            if (in && std::memcmp(header.magic, "VIF1KCK1", 8u) == 0)
            {
                kick.kickByteOffset = header.kickByteOffset;
                kick.vuDataSize = header.vuDataSize;
                kick.reason.resize(header.reasonLength);
                if (header.reasonLength != 0u)
                    in.read(kick.reason.data(), static_cast<std::streamsize>(header.reasonLength));
                kick.vuData.resize(header.vuDataSize);
                if (header.vuDataSize != 0u)
                    in.read(reinterpret_cast<char *>(kick.vuData.data()),
                            static_cast<std::streamsize>(header.vuDataSize));
                any = true;
            }
        }

        return any;
    }
}
