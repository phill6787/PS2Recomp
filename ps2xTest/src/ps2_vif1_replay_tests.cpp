#include "MiniTest.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_vif1_capture.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

// Replays the VIF1 DMA chain captured by PS2X_VIF1_DUMP at the moment an XGKICK
// aborted in the game. The unit suite already proves the interpreter arithmetic;
// this test exercises the bytes the game actually sent, including CHCR.TTE tag
// codes, chain tag types and UNPACK/MSCAL ordering.
//
// Set PS2X_VIF1_DUMP to the captured directory before running, or keep the dump
// at logs/vif1dump. With no dump the tests report a skip and pass, so the suite
// stays green on clean checkouts.
namespace
{
    constexpr uint32_t kVu1DataSize = 1024u * 16u;

    std::string dumpDirectory()
    {
        const char *env = std::getenv("PS2X_VIF1_DUMP");
        if (env != nullptr && env[0] != '\0')
            return std::string(env);
        return std::string("logs/vif1dump");
    }

    struct ReplayResult
    {
        bool loaded = false;
        uint32_t mscalCalls = 0u;
        uint32_t mscntCalls = 0u;
        uint64_t sentBytes = 0u;
        std::vector<uint32_t> mscalPcs;
        ps2x_vif1_capture::Stats stats;
        ps2x_vif1_capture::KickFile kick;
        std::vector<uint8_t> vuData;
        std::vector<uint8_t> vuDataBefore;
    };

    ReplayResult replayDump(const std::string &dir)
    {
        ReplayResult result;

        // The capture module is inert unless PS2X_VIF1_DUMP is set, and its
        // directory lookup is cached. Enable it before loadDump/reset so the
        // replay can read the counters back; otherwise the cached disabled
        // state makes every processed byte invisible and the accounting test
        // fails on a valid capture.
        if (std::getenv("PS2X_VIF1_DUMP") == nullptr)
        {
#ifdef _WIN32
            _putenv_s("PS2X_VIF1_DUMP", dir.c_str());
#else
            setenv("PS2X_VIF1_DUMP", dir.c_str(), 0);
#endif
        }

        std::vector<ps2x_vif1_capture::TransferFile> transfers;
        ps2x_vif1_capture::KickFile kick;
        if (!ps2x_vif1_capture::loadDump(dir.c_str(), transfers, kick))
            return result;

        PS2Memory mem;
        if (!mem.initialize())
            return result;

        std::memset(mem.getVU1Code(), 0, PS2_VU1_CODE_SIZE);
        std::memset(mem.getVU1Data(), 0, PS2_VU1_DATA_SIZE);
        mem.setVu1MscalCallback([&](uint32_t startPC, uint32_t, uint32_t) {
            ++result.mscalCalls;
            if (result.mscalPcs.size() < 16u)
                result.mscalPcs.push_back(startPC);
        });
        mem.setVu1MscntCallback([&](uint32_t, uint32_t) { ++result.mscntCalls; });
        result.vuDataBefore.assign(mem.getVU1Data(), mem.getVU1Data() + kVu1DataSize);

        ps2x_vif1_capture::reset();
        for (const ps2x_vif1_capture::TransferFile &transfer : transfers)
        {
            VIFRegisters &regs = mem.vif1_regs;
            regs.base = transfer.regs.base;
            regs.ofst = transfer.regs.ofst;
            regs.tops = transfer.regs.tops;
            regs.itop = transfer.regs.itop;
            regs.top = transfer.regs.top;
            regs.itops = transfer.regs.itops;
            regs.stat = transfer.regs.stat;
            regs.mode = transfer.regs.mode;
            regs.cycle = transfer.regs.cycle;
            regs.mask = transfer.regs.mask;
            regs.code = transfer.regs.code;
            regs.num = transfer.regs.num;
            std::memcpy(regs.row, transfer.regs.row, sizeof(regs.row));
            std::memcpy(regs.col, transfer.regs.col, sizeof(regs.col));
            mem.processVIF1Data(transfer.data.data(),
                                static_cast<uint32_t>(transfer.data.size()));
            result.sentBytes += transfer.data.size();
        }
        result.stats = ps2x_vif1_capture::stats();
        result.vuData.assign(mem.getVU1Data(), mem.getVU1Data() + kVu1DataSize);
        result.kick = std::move(kick);
        result.loaded = true;
        return result;
    }

    uint64_t readWrappedTag(const std::vector<uint8_t> &vu, uint32_t offset)
    {
        uint8_t qword[16] = {};
        for (uint32_t i = 0u; i < 16u; ++i)
            qword[i] = vu[(offset + i) % static_cast<uint32_t>(vu.size())];
        uint64_t tagLo = 0;
        std::memcpy(&tagLo, qword, sizeof(tagLo));
        return tagLo;
    }

    // Mirrors the runtime XGKICK walk: consume tags until EOP or until one full
    // lap of VU data memory and one tag header have been read.
    bool findEop(const std::vector<uint8_t> &vu, uint32_t offset,
                 uint32_t &tagCount, uint64_t &consumedBytes)
    {
        uint64_t sourceBytes = 0u;
        tagCount = 0u;
        while (sourceBytes < vu.size() + 16u)
        {
            const uint64_t tagLo = readWrappedTag(vu, static_cast<uint32_t>(
                                                       (offset + sourceBytes) % vu.size()));
            const uint32_t nloop = static_cast<uint32_t>(tagLo & 0x7FFFu);
            const uint32_t format = static_cast<uint32_t>((tagLo >> 58) & 0x3u);
            uint32_t nreg = static_cast<uint32_t>((tagLo >> 60) & 0xFu);
            if (nreg == 0u)
                nreg = 16u;

            uint64_t tagBytes = 16u;
            if (format == 0u)
                tagBytes += static_cast<uint64_t>(nloop) * nreg * 16u;
            else if (format == 1u)
                tagBytes += ((static_cast<uint64_t>(nloop) * nreg + 1u) & ~1ull) * 8u;
            else
                tagBytes += static_cast<uint64_t>(nloop) * 16u;

            ++tagCount;
            sourceBytes += tagBytes;
            if ((tagLo & (1ull << 15)) != 0u)
            {
                consumedBytes = sourceBytes;
                return true;
            }
        }
        consumedBytes = sourceBytes;
        return false;
    }

    std::string hex32(uint32_t value)
    {
        char buffer[16] = {};
        std::snprintf(buffer, sizeof(buffer), "0x%08x", value);
        return std::string(buffer);
    }
}

void register_ps2_vif1_replay_tests()
{
    MiniTest::Case("PS2Vif1Replay", [](TestCase &tc)
    {
        tc.Run("captured VIF1 chain replays without dropped bytes or unknown opcodes", [](TestCase &t)
        {
            const std::string dir = dumpDirectory();
            ReplayResult replay = replayDump(dir);
            if (!replay.loaded)
            {
                std::cout << "    [skip] no VIF1 capture at " << dir << '\n';
                return;
            }

            std::cout << "    transfers=" << replay.stats.transfers
                      << " bytes=" << replay.stats.bytesRecorded
                      << " processed=" << replay.stats.bytesProcessed
                      << " leftover=" << replay.stats.leftoverBytes
                      << " mscal=" << replay.mscalCalls
                      << " mscnt=" << replay.mscntCalls << '\n';
            if (!replay.mscalPcs.empty())
            {
                std::cout << "    mscal pcs:";
                for (uint32_t pc : replay.mscalPcs)
                    std::cout << ' ' << hex32(pc);
                std::cout << '\n';
            }
            std::cout << "    " << ps2x_vif1_capture::summary() << '\n';

            t.Equals(replay.stats.bytesProcessed + replay.stats.leftoverBytes,
                     replay.sentBytes,
                     "every replayed byte should be consumed or reported as leftover");
            t.Equals(replay.stats.unknownOpcodes, 0ull,
                     "the captured chain should contain no silent unknown VIFcodes");
        });

        tc.Run("captured VIF1 chain leaves the failing kick source unwritten", [](TestCase &t)
        {
            const std::string dir = dumpDirectory();
            ReplayResult replay = replayDump(dir);
            if (!replay.loaded)
            {
                std::cout << "    [skip] no VIF1 capture at " << dir << '\n';
                return;
            }

            if (replay.kick.vuData.empty())
            {
                std::cout << "    [skip] capture has no kick.bin\n";
                return;
            }
            if (replay.kick.kickByteOffset + 16u > replay.vuData.size() ||
                replay.kick.kickByteOffset + 16u > replay.kick.vuData.size())
            {
                t.Fail("kick source " + hex32(replay.kick.kickByteOffset) +
                       " is outside the VU1 data window");
                return;
            }

            const uint64_t replayedTag = readWrappedTag(replay.vuData, replay.kick.kickByteOffset);
            const uint64_t runtimeTag = readWrappedTag(replay.kick.vuData, replay.kick.kickByteOffset);

            std::cout << "    kick source=" << hex32(replay.kick.kickByteOffset)
                      << " reason=\"" << replay.kick.reason << "\"\n";
            std::cout << "    runtime tagLo=" << hex32(static_cast<uint32_t>(runtimeTag))
                      << " replayed tagLo=" << hex32(static_cast<uint32_t>(replayedTag))
                      << " mscal=" << replay.mscalCalls << '\n';

            // The captured window is the game uploading Path2 image data and
            // re-uploading VU1 microcode. It contains no UNPACK and no MSCAL, so
            // replaying it cannot touch VU1 data memory. If the replay writes
            // here, the VIF parser walked into a DIRECT image payload again.
            t.IsTrue(replay.vuData == replay.vuDataBefore,
                     "the captured chains should not write VU1 data memory");
            t.IsTrue(replayedTag == 0ull,
                     "the captured chains should not fabricate a packet at the kick source");

            for (uint32_t pc : replay.mscalPcs)
            {
                t.IsTrue(pc < PS2_VU1_CODE_SIZE,
                         "MSCAL target " + hex32(pc) + " should point inside VU1 code memory");
            }
        });

        tc.Run("captured kick terminates before one VU1 data lap", [](TestCase &t)
        {
            const std::string dir = dumpDirectory();
            ReplayResult replay = replayDump(dir);
            if (!replay.loaded)
            {
                std::cout << "    [skip] no VIF1 capture at " << dir << '\n';
                return;
            }
            if (replay.kick.vuData.empty())
            {
                std::cout << "    [skip] capture has no kick.bin\n";
                return;
            }

            uint32_t tagCount = 0u;
            uint64_t consumed = 0u;
            const bool eop = findEop(replay.kick.vuData, replay.kick.kickByteOffset,
                                     tagCount, consumed);
            std::cout << "    runtime snapshot: tags=" << tagCount
                      << " consumed=" << consumed << " eop=" << (eop ? "yes" : "no") << '\n';

            uint32_t replayedTags = 0u;
            uint64_t replayedConsumed = 0u;
            const bool replayedEop = findEop(replay.vuData, replay.kick.kickByteOffset,
                                             replayedTags, replayedConsumed);
            std::cout << "    replayed memory: tags=" << replayedTags
                      << " consumed=" << replayedConsumed
                      << " eop=" << (replayedEop ? "yes" : "no") << '\n';

            // This is the failure itself: the kick source holds no EOP-terminated
            // packet, in the live snapshot and in the replayed chain. The one-lap
            // guard in the VU core must abort this kick rather than loop.
            t.IsTrue(!eop, "the live kick source should terminate no packet within one lap");
            t.IsTrue(!replayedEop,
                     "the captured chain should not leave an EOP-terminated packet at the kick source");
        });
    });
}
