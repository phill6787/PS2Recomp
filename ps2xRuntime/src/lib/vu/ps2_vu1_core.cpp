#include "runtime/ps2_vu1.h"
#include "runtime/gs/ps2_gif_arbiter.h"
#include "runtime/gs/gs_frontend.h"
#include "runtime/ps2_memory.h"
#include "runtime/ps2_vif1_capture.h"
#include "runtime/ps2x_profile.h"
#include "ps2_vu1_detail.h"

#include <algorithm>
#include <atomic>
#include <cfenv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <new>
#include <ps2_log.h>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
    constexpr uint8_t laneForComponent(uint32_t component)
    {
        return static_cast<uint8_t>(1u << (3u - component));
    }

    // PS2X_VU_TRACE=1 also dumps every XGKICK source (first 32 bytes) so it can be
    // matched against the VIF1 UNPACK destinations logged by the VIF interpreter.
    bool vuTraceEnabled()
    {
        static const bool enabled = []()
        {
            const char *value = std::getenv("PS2X_VU_TRACE");
            return value != nullptr && value[0] != '\0' && value[0] != '0';
        }();
        return enabled;
    }

    bool vuTraceShouldLog()
    {
        constexpr uint64_t kBurst = 4000u;
        constexpr uint64_t kSample = 512u;
        static uint64_t seen = 0u;
        const uint64_t index = seen++;
        return index < kBurst || (index % kSample) == 0u;
    }

    // PS2X_VU_STAT=1 prints one [vu1stat] line a second from inside run(): how
    // many execute/resume calls happen, how many VU1 cycles they consume, and
    // whether the microprogram halts (E/D/T) or just burns the whole cycle
    // budget. This separates "VU1 is slow" from "MSCAL is being re-issued".
    bool vuStatEnabled()
    {
        static const bool enabled = []()
        {
            const char *value = std::getenv("PS2X_VU_STAT");
            return value != nullptr && value[0] != '\0' && value[0] != '0';
        }();
        return enabled;
    }

    // PS2X_VU_CALLTRACE=1 logs one line per run() invocation (i.e. per MSCAL/
    // MSCNT): entry/exit PC, cycles consumed, halt reason, and whether the code
    // memory at the entry PC was nonzero. Used to tell "VU1 spins waiting for
    // VIF1 data" apart from "VU1 halts correctly".
    bool vuCallTraceEnabled()
    {
        static const bool enabled = []()
        {
            const char *value = std::getenv("PS2X_VU_CALLTRACE");
            return value != nullptr && value[0] != '\0' && value[0] != '0';
        }();
        return enabled;
    }

    std::atomic<uint64_t> g_vuRunCalls{0u};
    std::atomic<uint64_t> g_vuExecuteCalls{0u};
    std::atomic<uint64_t> g_vuResumeCalls{0u};
    std::atomic<uint64_t> g_vuRunCycles{0u};
    std::atomic<uint64_t> g_vuRunNs{0u};
    std::atomic<uint64_t> g_vuExecNs{0u};
    std::atomic<uint64_t> g_vuEnded{0u};
    std::atomic<uint64_t> g_vuExhausted{0u};
    std::atomic<uint64_t> g_vuOther{0u};
    std::atomic<uint64_t> g_xgkickIssued{0u};
    std::atomic<uint64_t> g_xgkickSubmitted{0u};
    std::atomic<uint64_t> g_xgkickDropped{0u};
    std::atomic<uint32_t> g_vuLastExhaustPc{0u};

    // PS2X_VU_WATCH_PC=0x0218 traces the instruction stream (pc + raw upper/lower
    // words) for run() calls that begin at that PC, capped per call. Used to see
    // what a hot microprogram is actually doing.
    uint32_t vuWatchPc()
    {
        static const uint32_t pc = []()
        {
            const char *value = std::getenv("PS2X_VU_WATCH_PC");
            if (value == nullptr || value[0] == '\0')
                return 0xFFFFFFFFu;
            return static_cast<uint32_t>(std::strtoul(value, nullptr, 0));
        }();
        return pc;
    }

    // PS2X_VU_WATCH_STORE=0xSTART-0xEND logs every committed VU1 data-memory
    // store overlapping [start,end): issue PC, address, lane mask and the four
    // stored words. Used to see what a microprogram actually writes into the
    // XGKICK packet buffers.
    void vuStoreWatch(uint32_t address, uint32_t issuePc, uint8_t laneMask,
                      const uint32_t words[4])
    {
        static const std::pair<uint32_t, uint32_t> range = []()
        {
            const char *value = std::getenv("PS2X_VU_WATCH_STORE");
            if (value == nullptr || value[0] == '\0')
                return std::pair<uint32_t, uint32_t>{0u, 0u};
            char *dash = std::strchr(const_cast<char *>(value), '-');
            if (dash == nullptr)
                return std::pair<uint32_t, uint32_t>{0u, 0u};
            *dash = '\0';
            const uint32_t lo = static_cast<uint32_t>(std::strtoul(value, nullptr, 0));
            const uint32_t hi = static_cast<uint32_t>(std::strtoul(dash + 1, nullptr, 0));
            return std::pair<uint32_t, uint32_t>{lo, hi};
        }();
        if (range.second <= range.first || address >= range.second ||
            address + 16u <= range.first)
            return;
        static std::atomic<uint64_t> logged{0u};
        if (logged.fetch_add(1u, std::memory_order_relaxed) >= 60000u)
            return;
        std::fprintf(stderr,
                     "[vusw] pc=0x%04x addr=0x%04x mask=0x%02x "
                     "w=%08x %08x %08x %08x\n",
                     issuePc, address, static_cast<uint32_t>(laneMask),
                     words[0], words[1], words[2], words[3]);
    }

    // PS2X_VU_RF_DUMP=0xSTART-0xEND dumps the full VU1 register file (vf as raw
    // words, vi, acc, q/p/i, r, clip/status) at every XGKICK whose packet source
    // byte address falls inside [start,end). Used to compare register state
    // between healthy and degenerate kicks offline.
    uint32_t vuBits(float v)
    {
        uint32_t u;
        std::memcpy(&u, &v, 4);
        return u;
    }

    void vuRfDump(const VU1State &m_state, uint32_t sourceAddress, uint32_t issuePc,
                  const uint8_t *vuData, uint32_t vuDataSize)
    {
        static const std::vector<std::pair<uint32_t, uint32_t>> ranges = []()
        {
            std::vector<std::pair<uint32_t, uint32_t>> out;
            const char *value = std::getenv("PS2X_VU_RF_DUMP");
            if (value == nullptr || value[0] == '\0')
                return out;
            char buf[256];
            std::snprintf(buf, sizeof(buf), "%s", value);
            for (char *tok = std::strtok(buf, ","); tok != nullptr;
                 tok = std::strtok(nullptr, ","))
            {
                char *dash = std::strchr(tok, '-');
                if (dash == nullptr)
                    continue;
                *dash = '\0';
                const uint32_t lo = static_cast<uint32_t>(std::strtoul(tok, nullptr, 0));
                const uint32_t hi = static_cast<uint32_t>(std::strtoul(dash + 1, nullptr, 0));
                if (hi > lo)
                    out.emplace_back(lo, hi);
            }
            return out;
        }();
        bool inRange = false;
        for (const auto &r : ranges)
        {
            if (sourceAddress >= r.first && sourceAddress < r.second)
            {
                inRange = true;
                break;
            }
        }
        if (!inRange)
            return;
        static std::atomic<uint64_t> logged{0u};
        if (logged.fetch_add(1u, std::memory_order_relaxed) >= 20000u)
            return;
        std::fprintf(stderr, "[vurf] src=0x%05x pc=0x%04x r=0x%08x clip=0x%06x status=0x%03x mac=0x%04x q=%08x p=%08x i=%08x acc=",
                     sourceAddress, issuePc, m_state.r, m_state.clip & 0xFFFFFFu,
                     m_state.status & 0xFFFu, m_state.mac & 0xFFFFu,
                     vuBits(m_state.q),
                     vuBits(m_state.p),
                     vuBits(m_state.i));
        for (int c = 0; c < 4; ++c)
            std::fprintf(stderr, "%08x%s", vuBits(m_state.acc[c]), c == 3 ? "" : ",");
        std::fprintf(stderr, "\n  vi=");
        for (int r = 0; r < 16; ++r)
            std::fprintf(stderr, "%d,", m_state.vi[r]);
        std::fprintf(stderr, "\n  vf=");
        for (int r = 0; r < 32; ++r)
        {
            std::fprintf(stderr, "%d:", r);
            for (int c = 0; c < 4; ++c)
                std::fprintf(stderr, "%08x%s", vuBits(m_state.vf[r][c]), c == 3 ? "" : ",");
            std::fprintf(stderr, " ");
            if (r % 4 == 3)
                std::fprintf(stderr, "\n     ");
        }
        std::fprintf(stderr, "\n  pkt=");
        if (vuData != nullptr && vuDataSize != 0u)
        {
            for (uint32_t i = 0; i < vuDataSize; ++i)
                std::fprintf(stderr, "%02x", vuData[i]);
        }
        std::fprintf(stderr, "\n");
    }

    // Entry-PC histogram: distinguishes "the game legitimately runs thousands of
    // distinct microprograms" from "the same few programs are re-issued in a
    // retry/polling loop". VU1 execution is single-threaded (EE thread), so a
    // plain map is fine for this diagnostic.
    std::unordered_map<uint32_t, uint64_t> g_vuEntryPcCounts;

    void vuStatReport()
    {
        static std::atomic<int64_t> lastPrintMs{0};
        const int64_t nowMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();
        int64_t last = lastPrintMs.load(std::memory_order_relaxed);
        if (nowMs - last < 1000 || !lastPrintMs.compare_exchange_strong(last, nowMs))
            return;
        const uint64_t calls = g_vuRunCalls.exchange(0u);
        const uint64_t execs = g_vuExecuteCalls.exchange(0u);
        const uint64_t resumes = g_vuResumeCalls.exchange(0u);
        const uint64_t cycles = g_vuRunCycles.exchange(0u);
        const uint64_t ns = g_vuRunNs.exchange(0u);
        const uint64_t execNs = g_vuExecNs.exchange(0u);
        const uint64_t ended = g_vuEnded.exchange(0u);
        const uint64_t exhausted = g_vuExhausted.exchange(0u);
        const uint64_t other = g_vuOther.exchange(0u);
        const uint32_t lastExhaustPc = g_vuLastExhaustPc.load();
        const double avgCycles = calls != 0u ? static_cast<double>(cycles) / calls : 0.0;
        const double avgMs = calls != 0u ? static_cast<double>(ns) / calls / 1e6 : 0.0;
        const double execShare = ns != 0u ? static_cast<double>(execNs) / ns * 100.0 : 0.0;
        std::fprintf(stderr,
                     "[vu1stat] calls=%.0f exec=%llu resume=%llu cycles=%llu "
                     "avgCycles=%.0f avgMs=%.2f execNs=%.0f%% ended=%llu exhausted=%llu other=%llu "
                     "lastExhaustPc=0x%04x xgkick=%llu/%llu/%llu",
                     static_cast<double>(calls),
                     static_cast<unsigned long long>(execs),
                     static_cast<unsigned long long>(resumes),
                     static_cast<unsigned long long>(cycles), avgCycles, avgMs,
                     execShare,
                     static_cast<unsigned long long>(ended),
                     static_cast<unsigned long long>(exhausted),
                     static_cast<unsigned long long>(other), lastExhaustPc,
                     static_cast<unsigned long long>(g_xgkickIssued.exchange(0u)),
                     static_cast<unsigned long long>(g_xgkickSubmitted.exchange(0u)),
                     static_cast<unsigned long long>(g_xgkickDropped.exchange(0u)));
        // Top entry PCs this window — shows whether the call volume is spread
        // across many microprograms or concentrated on a few re-issued ones.
        std::vector<std::pair<uint32_t, uint64_t>> top(g_vuEntryPcCounts.begin(),
                                                    g_vuEntryPcCounts.end());
        std::sort(top.begin(), top.end(),
                  [](const auto &a, const auto &b) { return a.second > b.second; });
        const size_t shown = std::min<size_t>(top.size(), 6u);
        for (size_t i = 0; i < shown; ++i)
            std::fprintf(stderr, " pc%zu=0x%04x:%llu", i, top[i].first,
                         static_cast<unsigned long long>(top[i].second));
        std::fprintf(stderr, "\n");
        g_vuEntryPcCounts.clear();
        std::fflush(stderr);
    }
}

void VU1Interpreter::addVfRead(InstructionUsage &usage, uint8_t reg, uint8_t lanes)
{
    if (lanes == 0u)
        return;
    for (uint32_t index = 0; index < usage.vfReadCount; ++index)
    {
        if (usage.vfRead[index].reg == reg)
        {
            usage.vfRead[index].lanes |= lanes;
            return;
        }
    }
    if (usage.vfReadCount < usage.vfRead.size())
        usage.vfRead[usage.vfReadCount++] = {reg, lanes};
}

void VU1Interpreter::addVfWrite(InstructionUsage &usage, uint8_t reg, uint8_t lanes)
{
    if (reg == 0u || lanes == 0u)
        return;
    if (usage.vfWrite.reg == 0u)
        usage.vfWrite = {reg, lanes};
    else if (usage.vfWrite.reg == reg)
        usage.vfWrite.lanes |= lanes;
}

uint8_t VU1Interpreter::vfReadLanes(const InstructionUsage &usage, uint8_t reg)
{
    for (uint32_t index = 0; index < usage.vfReadCount; ++index)
    {
        if (usage.vfRead[index].reg == reg)
            return usage.vfRead[index].lanes;
    }
    return 0u;
}

VU1Interpreter::VU1Interpreter(Unit unit)
    : m_unit(unit)
{
    reset();
}

void VU1Interpreter::resetScheduler()
{
    m_flagPipeline = {};
    m_fdiv = {};
    m_efu = {};
    m_storePipeline = {};
    m_vfWritePipeline = {};
    m_viWritePipeline = {};
    m_accWritePipeline = {};
    m_xgkick = {};
    m_vfReady = {};
    m_viReady = {};
    m_accReady = {};
    m_vfLatestWrite = {};
    m_viLatestWrite = {};
    m_accLatestWrite = {};
    m_nextWriteSequence = 0;
    m_efuResourceReady = 0;
    m_commitReady.fill(std::numeric_limits<uint64_t>::max());
    m_readyCeiling = 0;
    m_workingClip = m_state.clip;
    m_viBranchBackupValue = 0;
    m_viBranchBackupReg = 0;
    m_viBranchBackupValid = false;
    m_stopRequested = false;
    m_pendingHaltD = false;
    m_pendingHaltT = false;
}

void VU1Interpreter::reset()
{
    std::memset(&m_state, 0, sizeof(m_state));
    m_state.vf[0][3] = 1.0f;
    m_state.q = 1.0f;
    m_state.r = 0x3F800000u;
    m_cycle = 0;
    resetScheduler();
}

float VU1Interpreter::broadcast(const float *vf, uint8_t bc)
{
    return normalizeOperand(vf[bc & 3u]);
}

float VU1Interpreter::normalizeOperand(float value) const
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    const uint32_t exponent = (bits >> 23) & 0xFFu;
    if (exponent == 0u)
    {
        bits &= 0x80000000u;
    }
    else if (exponent == 0xFFu)
    {
        bits = (bits & 0x80000000u) | 0x7F7FFFFFu;
    }
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

float VU1Interpreter::normalizeResult(float value, uint32_t &laneFlags) const
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    const uint32_t sign = bits & 0x80000000u;
    const uint32_t magnitude = bits & 0x7FFFFFFFu;
    const uint32_t exponent = (bits >> 23) & 0xFFu;

    laneFlags = sign != 0u ? 0x2u : 0u;
    if (magnitude == 0u)
    {
        laneFlags |= 0x1u;
    }
    else if (exponent == 0u)
    {
        laneFlags |= 0x5u;
        bits = sign;
    }
    else if (exponent == 0xFFu)
    {
        laneFlags |= 0x8u;
        bits = sign | 0x7F7FFFFFu;
    }

    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

uint32_t VU1Interpreter::microAddressMask() const
{
    return m_unit == Unit::VU1 ? 0x3FFFu : 0x0FFFu;
}

int32_t VU1Interpreter::readBranchVi(uint8_t reg) const
{
    if (reg == 0u)
        return 0;
    if (m_viBranchBackupValid &&
        m_viBranchBackupReg == reg)
    {
        return m_viBranchBackupValue;
    }
    return m_state.vi[reg];
}

void VU1Interpreter::recordViWriteForBranch(uint8_t reg, int32_t oldValue)
{
    if (reg == 0u)
        return;
    m_viBranchBackupValue = oldValue;
    m_viBranchBackupReg = reg;
    m_viBranchBackupValid = true;
}

void VU1Interpreter::applyDest(float *dst, const float *result, uint8_t dest)
{
    if (dest & 0x8u)
        dst[0] = result[0];
    if (dest & 0x4u)
        dst[1] = result[1];
    if (dest & 0x2u)
        dst[2] = result[2];
    if (dest & 0x1u)
        dst[3] = result[3];
}

void VU1Interpreter::applyDestAcc(const float *result, uint8_t dest)
{
    applyDest(m_state.acc, result, dest);
}

void VU1Interpreter::normalizeFmacResult(float *result, uint8_t dest,
                                         uint8_t laneFlags[4])
{
    for (uint32_t component = 0; component < 4u; ++component)
    {
        laneFlags[component] = 0u;
        if ((dest & laneForComponent(component)) == 0u)
            continue;

        double exactResult = 0.0;
        if (calculateFmacExactResult(component, exactResult))
        {
            laneFlags[component] = normalizeFmacExactResult(result[component], exactResult);
            continue;
        }

        uint32_t flags = 0u;
        result[component] = normalizeResult(result[component], flags);
        laneFlags[component] = static_cast<uint8_t>(flags);
    }
}

bool VU1Interpreter::calculateFmacExactResult(uint32_t component,
                                               double &result) const
{
    const uint32_t upper = m_currentUpperInstruction;
    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t special = op >= 0x3Cu
                                ? static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu))
                                : 0xFFu;
    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);

    const auto operand = [this](float value)
    {
        return static_cast<double>(normalizeOperand(value));
    };
    const auto vs = [&](uint32_t lane)
    {
        return operand(m_state.vf[fs][lane]);
    };
    const auto vt = [&](uint32_t lane)
    {
        return operand(m_state.vf[ft][lane]);
    };
    const auto acc = [&](uint32_t lane)
    {
        return operand(m_state.acc[lane]);
    };

    const double q = operand(m_state.q);
    const double i = operand(m_state.i);

    if (op < 0x3Cu)
    {
        if (op <= 0x03u)
            result = vs(component) + vt(op & 3u);
        else if (op <= 0x07u)
            result = vs(component) - vt(op & 3u);
        else if (op <= 0x0Bu)
            result = acc(component) + vs(component) * vt(op & 3u);
        else if (op <= 0x0Fu)
            result = acc(component) - vs(component) * vt(op & 3u);
        else if (op >= 0x18u && op <= 0x1Bu)
            result = vs(component) * vt(op & 3u);
        else
        {
            switch (op)
            {
            case 0x1Cu:
                result = vs(component) * q;
                break;
            case 0x1Eu:
                result = vs(component) * i;
                break;
            case 0x20u:
                result = vs(component) + q;
                break;
            case 0x21u:
                result = acc(component) + vs(component) * q;
                break;
            case 0x22u:
                result = vs(component) + i;
                break;
            case 0x23u:
                result = acc(component) + vs(component) * i;
                break;
            case 0x24u:
                result = vs(component) - q;
                break;
            case 0x25u:
                result = acc(component) - vs(component) * q;
                break;
            case 0x26u:
                result = vs(component) - i;
                break;
            case 0x27u:
                result = acc(component) - vs(component) * i;
                break;
            case 0x28u:
                result = vs(component) + vt(component);
                break;
            case 0x29u:
                result = acc(component) + vs(component) * vt(component);
                break;
            case 0x2Au:
                result = vs(component) * vt(component);
                break;
            case 0x2Cu:
                result = vs(component) - vt(component);
                break;
            case 0x2Du:
                result = acc(component) - vs(component) * vt(component);
                break;
            case 0x2Eu:
            {
                static constexpr uint8_t left[4] = {1u, 2u, 0u, 3u};
                static constexpr uint8_t right[4] = {2u, 0u, 1u, 3u};
                result = component == 3u
                             ? 0.0
                             : acc(component) - vs(left[component]) * vt(right[component]);
                break;
            }
            default:
                return false;
            }
        }
        return true;
    }

    if (special <= 0x03u)
        result = vs(component) + vt(special & 3u);
    else if (special <= 0x07u)
        result = vs(component) - vt(special & 3u);
    else if (special <= 0x0Bu)
        result = acc(component) + vs(component) * vt(special & 3u);
    else if (special <= 0x0Fu)
        result = acc(component) - vs(component) * vt(special & 3u);
    else if (special >= 0x18u && special <= 0x1Bu)
        result = vs(component) * vt(special & 3u);
    else
    {
        switch (special)
        {
        case 0x1Cu:
            result = vs(component) * q;
            break;
        case 0x1Eu:
            result = vs(component) * i;
            break;
        case 0x20u:
            result = vs(component) + q;
            break;
        case 0x21u:
            result = acc(component) + vs(component) * q;
            break;
        case 0x22u:
            result = vs(component) + i;
            break;
        case 0x23u:
            result = acc(component) + vs(component) * i;
            break;
        case 0x24u:
            result = vs(component) - q;
            break;
        case 0x25u:
            result = acc(component) - vs(component) * q;
            break;
        case 0x26u:
            result = vs(component) - i;
            break;
        case 0x27u:
            result = acc(component) - vs(component) * i;
            break;
        case 0x28u:
            result = vs(component) + vt(component);
            break;
        case 0x29u:
            result = acc(component) + vs(component) * vt(component);
            break;
        case 0x2Au:
            result = vs(component) * vt(component);
            break;
        case 0x2Cu:
            result = vs(component) - vt(component);
            break;
        case 0x2Du:
            result = acc(component) - vs(component) * vt(component);
            break;
        case 0x2Eu:
        {
            static constexpr uint8_t left[4] = {1u, 2u, 0u, 3u};
            static constexpr uint8_t right[4] = {2u, 0u, 1u, 3u};
            result = component == 3u
                         ? 0.0
                         : vs(left[component]) * vt(right[component]);
            break;
        }
        default:
            return false;
        }
    }
    return true;
}

uint8_t VU1Interpreter::normalizeFmacExactResult(float &value,
                                                  double exactResult) const
{
    const bool negative = std::signbit(exactResult);
    const double magnitude = std::fabs(exactResult);
    const double maximum = static_cast<double>(std::numeric_limits<float>::max());
    const double minimum = static_cast<double>(std::numeric_limits<float>::min());
    uint8_t flags = negative ? 0x2u : 0u;

    uint32_t bits = negative ? 0x80000000u : 0u;
    if (magnitude == 0.0)
    {
        flags |= 0x1u;
        std::memcpy(&value, &bits, sizeof(value));
    }
    else if (magnitude > maximum)
    {
        flags |= 0x8u;
        bits |= 0x7F7FFFFFu;
        std::memcpy(&value, &bits, sizeof(value));
    }
    else if (magnitude < minimum)
    {
        flags |= 0x5u;
        std::memcpy(&value, &bits, sizeof(value));
    }

    return flags;
}

uint32_t VU1Interpreter::calculateFmacProductSticky(uint8_t dest) const
{
    uint32_t extraSticky = 0u;
    const uint32_t upper = m_currentUpperInstruction;
    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t special = op >= 0x3Cu ? static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu)) : 0xFFu;
    const bool productSum =
        (op >= 0x08u && op <= 0x0Fu) ||
        op == 0x21u || op == 0x23u || op == 0x25u || op == 0x27u ||
        op == 0x29u || op == 0x2Du || op == 0x2Eu ||
        (special >= 0x08u && special <= 0x0Fu) ||
        special == 0x21u || special == 0x23u || special == 0x25u ||
        special == 0x27u || special == 0x29u || special == 0x2Du;
    if (!productSum)
        return 0u;

    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);
    for (uint32_t component = 0; component < 4u; ++component)
    {
        if ((dest & laneForComponent(component)) == 0u)
            continue;
        static constexpr uint8_t crossLeft[4] = {1u, 2u, 0u, 3u};
        static constexpr uint8_t crossRight[4] = {2u, 0u, 1u, 3u};
        const uint8_t leftComponent = op == 0x2Eu ? crossLeft[component] : static_cast<uint8_t>(component);
        const float left = normalizeOperand(m_state.vf[fs][leftComponent]);
        float right = 0.0f;
        if ((op >= 0x08u && op <= 0x0Fu) || (special >= 0x08u && special <= 0x0Fu))
        {
            right = normalizeOperand(m_state.vf[ft][(op >= 0x08u && op <= 0x0Fu ? op : special) & 3u]);
        }
        else if (op == 0x21u || op == 0x25u || special == 0x21u || special == 0x25u)
        {
            right = normalizeOperand(m_state.q);
        }
        else if (op == 0x23u || op == 0x27u || special == 0x23u || special == 0x27u)
        {
            right = normalizeOperand(m_state.i);
        }
        else if (op == 0x2Eu)
        {
            right = normalizeOperand(m_state.vf[ft][crossRight[component]]);
        }
        else
        {
            right = normalizeOperand(m_state.vf[ft][component]);
        }

        float product = left * right;
        const double exactProduct = static_cast<double>(left) * static_cast<double>(right);
        const uint8_t productFlags = normalizeFmacExactResult(product, exactProduct);
        // Product-sum instructions report Z/S/U/O from the add/subtract result
        // as current flags, while every product condition accumulates into the
        // corresponding sticky flag.
        extraSticky |= productFlags & 0xFu;
    }
    return extraSticky;
}

void VU1Interpreter::updateFmacFlags(const uint8_t laneFlags[4], uint8_t dest,
                                     uint32_t extraSticky)
{
    if (dest == 0u)
        return;

    uint32_t mac = 0u;
    uint32_t status = 0u;
    for (uint32_t component = 0; component < 4u; ++component)
    {
        const uint8_t lane = laneForComponent(component);
        if ((dest & lane) == 0u)
            continue;

        const uint32_t flags = laneFlags[component];
        if ((flags & 0x1u) != 0u)
            mac |= lane;
        if ((flags & 0x2u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 4;
        if ((flags & 0x4u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 8;
        if ((flags & 0x8u) != 0u)
            mac |= static_cast<uint32_t>(lane) << 12;
        status |= flags;
    }

    FlagPipelineEntry *entry = nullptr;
    for (FlagPipelineEntry &candidate : m_flagPipeline)
    {
        if (!candidate.valid)
        {
            entry = &candidate;
            break;
        }
    }
    if (!entry)
    {
        reportReservedInstruction(true, 0xFFFFFFFFu);
        return;
    }

    *entry = {};
    entry->valid = true;
    entry->issueCycle = m_cycle;
    entry->readyCycle = m_cycle + kFmacLatency;
    entry->mac = mac;
    entry->status = status;
    entry->extraSticky = extraSticky;
    entry->writesMac = true;
    entry->writesStatus = true;
    noteCommitReady(CommitFlag, entry->readyCycle);
}

void VU1Interpreter::applyFmacDest(float *dst, float *result, uint8_t dest)
{
    uint8_t laneFlags[4]{};
    normalizeFmacResult(result, dest, laneFlags);
    updateFmacFlags(laneFlags, dest, calculateFmacProductSticky(dest));
    applyDest(dst, result, dest);
}

void VU1Interpreter::applyFmacDestAcc(float *result, uint8_t dest)
{
    uint8_t laneFlags[4]{};
    normalizeFmacResult(result, dest, laneFlags);
    updateFmacFlags(laneFlags, dest, calculateFmacProductSticky(dest));
    applyDestAcc(result, dest);
}

void VU1Interpreter::queueFsset(uint16_t immediate)
{
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (entry.valid && entry.issueCycle == m_cycle)
            entry.writesStatus = false;
    }

    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            entry.status = static_cast<uint32_t>(immediate) & 0xFC0u;
            entry.writesSticky = true;
            noteCommitReady(CommitFlag, entry.readyCycle);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFEu);
}

void VU1Interpreter::queueClip(uint32_t clip)
{
    m_workingClip = ((m_workingClip << 6) | (clip & 0x3Fu)) & 0xFFFFFFu;
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            entry.clip = m_workingClip;
            entry.writesClip = true;
            noteCommitReady(CommitFlag, entry.readyCycle);
            return;
        }
    }
    reportReservedInstruction(true, 0xFFFFFFFDu);
}

void VU1Interpreter::queueFcset(uint32_t clip)
{
    m_workingClip = clip & 0xFFFFFFu;
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (entry.valid && entry.issueCycle == m_cycle)
            entry.writesClip = false;
    }
    for (FlagPipelineEntry &entry : m_flagPipeline)
    {
        if (!entry.valid)
        {
            entry = {};
            entry.valid = true;
            entry.issueCycle = m_cycle;
            entry.readyCycle = m_cycle + kFmacLatency;
            entry.clip = m_workingClip;
            entry.writesClip = true;
            noteCommitReady(CommitFlag, entry.readyCycle);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFAu);
}

void VU1Interpreter::queueQ(float value, uint32_t latency, uint32_t statusDi)
{
    uint32_t ignoredFlags = 0u;
    value = normalizeResult(value, ignoredFlags);
    m_fdiv.valid = true;
    m_fdiv.readyCycle = m_cycle + latency;
    m_fdiv.value = value;
    m_fdiv.statusDi = statusDi & 0x30u;
    noteCommitReady(CommitFdiv, m_fdiv.readyCycle);
    m_readyCeiling = std::max(m_readyCeiling, m_fdiv.readyCycle);
}

void VU1Interpreter::queueP(float value, uint32_t latency)
{
    uint32_t ignoredFlags = 0u;
    value = normalizeResult(value, ignoredFlags);
    for (ScalarPipelineEntry &entry : m_efu)
    {
        if (!entry.valid)
        {
            entry.valid = true;
            entry.readyCycle = m_cycle + latency;
            entry.value = value;
            // EFU throughput is one cycle shorter than result visibility.
            m_efuResourceReady = m_cycle + (latency > 0u ? latency - 1u : 0u);
            noteCommitReady(CommitEfu, entry.readyCycle);
            m_readyCeiling = std::max({m_readyCeiling, entry.readyCycle, m_efuResourceReady});
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF9u);
}

void VU1Interpreter::queueStore(uint32_t address, const uint32_t words[4], uint8_t laneMask)
{
    for (PendingStore &store : m_storePipeline)
    {
        if (!store.valid)
        {
            store.valid = true;
            store.readyCycle = m_cycle + 1u;
            store.address = address;
            store.issuePc = m_state.pc;
            store.laneMask = laneMask;
            std::copy(words, words + 4, store.words.begin());
            noteCommitReady(CommitStore, store.readyCycle);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFFCu);
}

void VU1Interpreter::queueVfWrite(uint8_t reg, uint8_t laneMask,
                                  const float value[4], uint32_t latency)
{
    if (reg == 0u || laneMask == 0u)
        return;
    for (PendingVfWrite &write : m_vfWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            write.sequence = ++m_nextWriteSequence;
            write.reg = reg;
            write.laneMask = laneMask;
            std::copy(value, value + 4, write.value.begin());
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((laneMask & laneForComponent(component)) != 0u)
                    m_vfLatestWrite[reg][component] = write.sequence;
            }
            noteCommitReady(CommitVfWrite, write.readyCycle);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF7u);
}

void VU1Interpreter::queueViWrite(uint8_t reg, int32_t value, uint32_t latency)
{
    if (reg == 0u)
        return;
    for (PendingViWrite &write : m_viWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            write.sequence = ++m_nextWriteSequence;
            write.reg = reg;
            write.value = value;
            m_viLatestWrite[reg] = write.sequence;
            noteCommitReady(CommitViWrite, write.readyCycle);
            return;
        }
    }
    reportReservedInstruction(false, 0xFFFFFFF6u);
}

void VU1Interpreter::queueAccWrite(uint8_t laneMask, const float value[4], uint32_t latency)
{
    if (laneMask == 0u)
        return;
    for (PendingAccWrite &write : m_accWritePipeline)
    {
        if (!write.valid)
        {
            write = {};
            write.valid = true;
            write.readyCycle = m_cycle + latency;
            write.sequence = ++m_nextWriteSequence;
            write.laneMask = laneMask;
            std::copy(value, value + 4, write.value.begin());
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((laneMask & laneForComponent(component)) != 0u)
                    m_accLatestWrite[component] = write.sequence;
            }
            noteCommitReady(CommitAccWrite, write.readyCycle);
            return;
        }
    }
    reportReservedInstruction(true, 0xFFFFFFF5u);
}

void VU1Interpreter::noteCommitReady(uint8_t group, uint64_t readyCycle)
{
    if (readyCycle < m_commitReady[group])
        m_commitReady[group] = readyCycle;
}

void VU1Interpreter::commitReadyPipelines()
{
    if (m_cycle >= m_commitReady[CommitFlag])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (FlagPipelineEntry &entry : m_flagPipeline)
        {
            if (!entry.valid)
                continue;
            if (entry.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, entry.readyCycle);
                continue;
            }

            if (entry.writesMac)
                m_state.mac = entry.mac;
            if (entry.writesStatus)
            {
                const uint32_t current = entry.status & 0xFu;
                m_state.status = (m_state.status & 0xFF0u) | current | ((current | entry.extraSticky) << 6);
            }
            if (entry.writesSticky)
            {
                m_state.status = (m_state.status & 0x03Fu) | (entry.status & 0xFC0u);
            }
            if (entry.writesClip)
                m_state.clip = entry.clip;
            entry = {};
        }
        m_commitReady[CommitFlag] = nextReady;
    }

    if (m_cycle >= m_commitReady[CommitFdiv])
    {
        if (m_fdiv.valid && m_fdiv.readyCycle <= m_cycle)
        {
            m_state.q = m_fdiv.value;
            const uint32_t currentDi = m_fdiv.statusDi & 0x30u;
            m_state.status = (m_state.status & 0xFCFu) | currentDi | (currentDi << 6);
            m_fdiv = {};
        }
        m_commitReady[CommitFdiv] = m_fdiv.valid ? m_fdiv.readyCycle
                                              : std::numeric_limits<uint64_t>::max();
    }

    if (m_cycle >= m_commitReady[CommitEfu])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (ScalarPipelineEntry &entry : m_efu)
        {
            if (!entry.valid)
                continue;
            if (entry.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, entry.readyCycle);
                continue;
            }
            m_state.p = entry.value;
            entry = {};
        }
        m_commitReady[CommitEfu] = nextReady;
    }

    if (m_cycle >= m_commitReady[CommitStore])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (PendingStore &store : m_storePipeline)
        {
            if (!store.valid)
                continue;
            if (store.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, store.readyCycle);
                continue;
            }
            if (m_activeVuData && store.address + 16u <= m_activeVuDataSize)
            {
                uint32_t oldWords[4]{};
                std::memcpy(oldWords, m_activeVuData + store.address, sizeof(oldWords));
                for (uint32_t component = 0; component < 4u; ++component)
                {
                    if ((store.laneMask & laneForComponent(component)) != 0u)
                        oldWords[component] = store.words[component];
                }
                std::memcpy(m_activeVuData + store.address, oldWords, sizeof(oldWords));
                vuStoreWatch(store.address, store.issuePc, store.laneMask,
                             store.words.data());
            }
            store = {};
        }
        m_commitReady[CommitStore] = nextReady;
    }

    if (m_cycle >= m_commitReady[CommitVfWrite])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (PendingVfWrite &write : m_vfWritePipeline)
        {
            if (!write.valid)
                continue;
            if (write.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, write.readyCycle);
                continue;
            }
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((write.laneMask & laneForComponent(component)) != 0u &&
                    m_vfLatestWrite[write.reg][component] == write.sequence)
                {
                    m_state.vf[write.reg][component] = write.value[component];
                }
            }
            write = {};
        }
        m_commitReady[CommitVfWrite] = nextReady;
    }

    if (m_cycle >= m_commitReady[CommitViWrite])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (PendingViWrite &write : m_viWritePipeline)
        {
            if (!write.valid)
                continue;
            if (write.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, write.readyCycle);
                continue;
            }
            if (m_viLatestWrite[write.reg] == write.sequence)
                m_state.vi[write.reg] = static_cast<int16_t>(write.value);
            write = {};
        }
        m_commitReady[CommitViWrite] = nextReady;
    }

    if (m_cycle >= m_commitReady[CommitAccWrite])
    {
        uint64_t nextReady = std::numeric_limits<uint64_t>::max();
        for (PendingAccWrite &write : m_accWritePipeline)
        {
            if (!write.valid)
                continue;
            if (write.readyCycle > m_cycle)
            {
                nextReady = std::min(nextReady, write.readyCycle);
                continue;
            }
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((write.laneMask & laneForComponent(component)) != 0u &&
                    m_accLatestWrite[component] == write.sequence)
                {
                    m_state.acc[component] = write.value[component];
                }
            }
            write = {};
        }
        m_commitReady[CommitAccWrite] = nextReady;
    }
}

void VU1Interpreter::progressXgkick()
{
    if (!m_xgkick.active || !m_activeVuData || m_activeVuDataSize == 0u)
        return;

    ++m_xgkick.cycleCredit;

    // One XGKICK can describe a whole frame, so the packet buffer grows with the tags
    // instead of being capped at a single 64 KB page. Completed tags are submitted to
    // GIF during the kick once the buffer passes kFlushThreshold, so a multi-megabyte
    // kick never has to fit in memory at once. Only an impossible tag can abort.
    auto ensurePacketCapacity = [this](uint64_t required) -> bool
    {
        if (required <= m_xgkick.packet.size())
            return true;
        if (required > XgkickPipeline::kMaxBufferSize)
            return false;
        const uint64_t rounded = (required + 0xFFFFull) & ~0xFFFFull;
        const size_t target = static_cast<size_t>(
            std::min<uint64_t>(rounded, XgkickPipeline::kMaxBufferSize));
        try
        {
            m_xgkick.packet.resize(target);
        }
        catch (const std::bad_alloc &)
        {
            return false;
        }
        return true;
    };

    auto failXgkick = [this](const char *reason, uint64_t tagLo, uint32_t nloop,
                             uint32_t format, uint32_t nreg, uint64_t tagBytes)
    {
        static std::atomic<uint32_t> s_failureCount{0u};
        g_xgkickDropped.fetch_add(1u, std::memory_order_relaxed);
        const uint32_t index = s_failureCount.fetch_add(1u, std::memory_order_relaxed);
        if (index < 4u)
        {
            char firstBytes[3 * 32 + 1] = {};
            const uint32_t dumpBytes = std::min<uint32_t>(32u, m_xgkick.copiedBytes);
            for (uint32_t i = 0; i < dumpBytes; ++i)
            {
                ::snprintf(firstBytes + i * 3, 4, "%02x ",
                           m_xgkick.packet[i]);
            }

            RUNTIME_ERROR("[VU1 xgkick] " << reason
                          << " source=0x" << std::hex << m_xgkick.sourceAddress
                          << " tagLo=0x" << tagLo
                          << " nloop=" << std::dec << nloop
                          << " eop=" << ((tagLo >> 15) & 1u)
                          << " flg=" << format
                          << " nreg=" << nreg
                          << " tagBytes=" << tagBytes
                          << " copied=" << m_xgkick.copiedBytes
                          << " sourceBytes=" << m_xgkick.sourceBytes
                          << " tags=" << m_xgkick.tagCount
                          << " first=" << firstBytes
                          << " cap=" << XgkickPipeline::kMaxBufferSize
                          << " (kick aborted, data dropped)\n");
        }
        // One dump per process run: the first failure has the freshest DMA ring.
        if (index == 0u)
        {
            ps2x_vif1_capture::dump(reason, m_xgkick.sourceAddress,
                                    m_activeVuData, m_activeVuDataSize);
        }
        m_xgkick.active = false;
    };

    // Phase 1: walk the GIFtag chain in VU1 data memory and confirm it reaches
    // EOP before a single byte is committed to GIF. XGKICK sources wrap at
    // 16 KB, so a kick may legitimately stream far more than one lap — but a
    // kick issued against a source that does not hold a packet (stale VI,
    // microprogram that never wrote its output) parses as an endless chain
    // of tiny tags over vertex data. Scanning first means a bad kick drops
    // everything instead of flushing megabytes of garbage primitives.
    if (!m_xgkick.scanComplete)
    {
        if (!scanXgkickChain())
        {
            failXgkick("no EOP within transfer cap", 0u, 0u, 0u, 0u, 0u);
            return;
        }
        m_xgkick.scanComplete = true;
        if (!ensurePacketCapacity(m_xgkick.packetBytes))
        {
            failXgkick("packet exceeds cap", 0u, 0u, 0u, 0u, 0u);
            return;
        }
    }

    // Phase 2: copy the validated packet at the same cycle-paced rate as
    // before (2 cycle-credit per 16 source bytes).
    while (m_xgkick.active && m_xgkick.cycleCredit >= 2u)
    {
        m_xgkick.cycleCredit -= 2u;

        if (m_xgkick.copiedBytes >= m_xgkick.packetBytes)
        {
            finishXgkick();
            return;
        }

        for (uint32_t i = 0; i < 16u; ++i)
        {
            const uint32_t source = (m_xgkick.sourceAddress + m_xgkick.sourceBytes + i) % m_activeVuDataSize;
            m_xgkick.packet[m_xgkick.copiedBytes + i] = m_activeVuData[source];
        }
        m_xgkick.copiedBytes += 16u;
        m_xgkick.sourceBytes += 16u;
    }
}

bool VU1Interpreter::scanXgkickChain()
{
    uint64_t pos = 0;
    uint32_t tags = 0;
    m_xgkick.totalBytes = 0;

    while (pos < XgkickPipeline::kMaxBufferSize)
    {
        uint64_t tagLo = 0;
        for (uint32_t i = 0; i < 8u; ++i)
        {
            const uint32_t src = static_cast<uint32_t>(
                (m_xgkick.sourceAddress + pos + i) % m_activeVuDataSize);
            tagLo |= static_cast<uint64_t>(m_activeVuData[src]) << (i * 8u);
        }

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
        else // FLG=2/3: NLOOP qwords of image data (FLG=3 behaves like IMAGE)
            tagBytes += static_cast<uint64_t>(nloop) * 16u;

        pos += tagBytes;
        m_xgkick.totalBytes += static_cast<uint32_t>(tagBytes);
        ++tags;

        if (((tagLo >> 15) & 1u) != 0u)
        {
            m_xgkick.packetBytes = static_cast<uint32_t>(pos);
            m_xgkick.tagCount = tags;
            return true;
        }
    }

    m_xgkick.tagCount = tags;
    return false;
}

void VU1Interpreter::finishXgkick()
{
    if (!m_xgkick.active)
        return;

    const uint32_t size = m_xgkick.copiedBytes;
    g_xgkickSubmitted.fetch_add(1u, std::memory_order_relaxed);
    vuRfDump(m_state, m_xgkick.sourceAddress, m_state.pc,
             m_xgkick.packet.data(), size < 256u ? size : 256u);
    if (m_activeMemory)
        m_activeMemory->submitGifPacket(GifPathId::Path1, m_xgkick.packet.data(), size);
    else if (m_activeGs)
        m_activeGs->processGIFPacket(m_xgkick.packet.data(), size);
    m_xgkick.active = false;
}

void VU1Interpreter::startXgkick(uint32_t qwordAddress)
{
    if (m_unit != Unit::VU1 || !m_activeVuData || m_activeVuDataSize < 16u)
        return;

    const uint32_t sourceAddress = (qwordAddress * 16u) % m_activeVuDataSize;
    if (vuTraceEnabled() && vuTraceShouldLog())
    {
        unsigned char head[64];
        uint32_t nonZero = 0u;
        for (uint32_t i = 0; i < 64u; ++i)
        {
            head[i] = m_activeVuData[(sourceAddress + i) % m_activeVuDataSize];
            if (head[i] != 0u)
                ++nonZero;
        }
        std::fprintf(stderr, "[VU1 XGKICK] vi=0x%04x byteOff=0x%05x dataSize=0x%x nz=%u/64 head=",
                     qwordAddress, sourceAddress, m_activeVuDataSize, nonZero);
        for (uint32_t i = 0; i < 64u; ++i)
            std::fprintf(stderr, "%02x", head[i]);
        std::fprintf(stderr, "\n");
    }
    // Keep the packet capacity between kicks so a per-frame XGKICK does not reallocate
    // its buffer every time it is issued.
    const size_t packetCapacity = m_xgkick.packet.capacity();
    if (m_xgkick.active)
        g_xgkickDropped.fetch_add(1u, std::memory_order_relaxed); // superseded mid-transfer
    m_xgkick = {};
    m_xgkick.packet.reserve(packetCapacity != 0u ? packetCapacity
                                                 : XgkickPipeline::kInitialBufferSize);
    m_xgkick.active = true;
    m_xgkick.sourceAddress = sourceAddress;
    m_xgkick.cycleCredit = 1u; // XGKICK's issue cycle counts toward PATH1.
    m_xgkick.issueCycle = m_cycle;
    g_xgkickIssued.fetch_add(1u, std::memory_order_relaxed);

    // Native-pipeline capture: PS2X_VU1_DUMP=<dir> writes the full VU1 data
    // memory snapshot for every XGKICK (vu1_NNNNNN.bin), for offline vertex
    // stride analysis before the OpenGL path exists.
    // OFF unless the env var is explicitly set.
    static const char *dumpDir = std::getenv("PS2X_VU1_DUMP");
    static uint64_t dumpSeq = 0;
    if (dumpDir && *dumpDir && (dumpSeq++ % 251u) == 0u)
    {
        char path[1024];
        std::snprintf(path, sizeof(path), "%s/vu1_%06llu.bin",
                      dumpDir, static_cast<unsigned long long>(dumpSeq++));
        std::error_code ec;
        std::filesystem::create_directories(dumpDir, ec);
        std::fprintf(stderr, "[vu1dump] seq=%llu src=0x%05x qw=0x%04x pc=0x%04x file=%s\n",
                     static_cast<unsigned long long>(dumpSeq - 1u), sourceAddress,
                     qwordAddress, m_state.pc, path);
        if (FILE *f = std::fopen(path, "wb"))
        {
            std::fwrite(m_activeVuData, 1, m_activeVuDataSize, f);
            std::fclose(f);
        }
        // Instruction memory snapshot too — lets offline analysis decode the
        // microprogram that issued this kick.
        if (m_activeMemory)
        {
            char codePath[1024];
            std::snprintf(codePath, sizeof(codePath), "%s/vu1code_%06llu.bin",
                          dumpDir, static_cast<unsigned long long>(dumpSeq - 1u));
            if (FILE *cf = std::fopen(codePath, "wb"))
            {
                std::fwrite(m_activeMemory->getVU1Code(), 1, PS2_VU1_CODE_SIZE, cf);
                std::fclose(cf);
            }
        }
    }
}

void VU1Interpreter::advanceOneCycle()
{
    ++m_cycle;
    m_state.cycles = m_cycle;
    // LSU commits become visible at the cycle boundary before PATH1 consumes
    // its next qword from VU memory.
    commitReadyPipelines();
    progressXgkick();
}

void VU1Interpreter::advanceTo(uint64_t targetCycle)
{
    while (m_cycle < targetCycle)
        advanceOneCycle();
}

bool VU1Interpreter::pipelinesPending() const
{
    if (m_fdiv.valid || m_xgkick.active)
        return true;
    for (const ScalarPipelineEntry &entry : m_efu)
        if (entry.valid)
            return true;
    for (const FlagPipelineEntry &entry : m_flagPipeline)
        if (entry.valid)
            return true;
    for (const PendingStore &store : m_storePipeline)
        if (store.valid)
            return true;
    for (const PendingVfWrite &write : m_vfWritePipeline)
        if (write.valid)
            return true;
    for (const PendingViWrite &write : m_viWritePipeline)
        if (write.valid)
            return true;
    for (const PendingAccWrite &write : m_accWritePipeline)
        if (write.valid)
            return true;
    return false;
}

void VU1Interpreter::flushPipelines()
{
    while (pipelinesPending())
        advanceOneCycle();
}

uint64_t VU1Interpreter::calculatePairReadyCycle(const DecodedInstructionPair &decoded) const
{
    // Every readiness value this function can observe is bounded by
    // m_readyCeiling; once m_cycle passes it the pair cannot stall. XGKICK is
    // the exception: it always costs one extra cycle while active.
    if (m_cycle >= m_readyCeiling &&
        !(decoded.lowerUsage.pipeline == PipelineXgkick && m_xgkick.active))
    {
        return m_cycle;
    }

    uint64_t ready = m_cycle;
    const InstructionUsage *usages[2] = {
        &decoded.upperUsage,
        &decoded.lowerUsage};
    for (const InstructionUsage *usage : usages)
    {
        if (!usage)
            continue;
        for (uint32_t index = 0; index < usage->vfReadCount; ++index)
        {
            const VfAccess &access = usage->vfRead[index];
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((access.lanes & laneForComponent(component)) != 0u)
                    ready = std::max(ready, m_vfReady[access.reg][component]);
            }
        }
        if (usage->viRead != 0u)
        {
            for (uint32_t reg = 1; reg < m_viReady.size(); ++reg)
            {
                if ((usage->viRead & (1u << reg)) != 0u)
                    ready = std::max(ready, m_viReady[reg]);
            }
        }
        if (usage->accRead != 0u)
        {
            for (uint32_t component = 0; component < 4u; ++component)
            {
                if ((usage->accRead & laneForComponent(component)) != 0u)
                    ready = std::max(ready, m_accReady[component]);
            }
        }
    }

    if (decoded.lowerUsage.pipeline == PipelineFdiv && m_fdiv.valid)
        ready = std::max(ready, m_fdiv.readyCycle);
    if (decoded.lowerUsage.pipeline == PipelineEfu)
        ready = std::max(ready, m_efuResourceReady);
    if (decoded.lowerUsage.waitQ && m_fdiv.valid)
        ready = std::max(ready, m_fdiv.readyCycle);
    if (decoded.lowerUsage.waitP)
    {
        for (const ScalarPipelineEntry &entry : m_efu)
            if (entry.valid)
                ready = std::max(ready, entry.readyCycle);
    }
    if (decoded.lowerUsage.pipeline == PipelineXgkick && m_xgkick.active)
        ready = std::max(ready, m_cycle + 1u);
    return ready;
}

void VU1Interpreter::markPairWrites(const DecodedInstructionPair &decoded)
{
    uint64_t pairReadyCeiling = m_cycle;
    const VfAccess lowerWrite = decoded.lowerUsage.vfWrite;
    if (lowerWrite.reg != 0u &&
        decoded.suppressedLowerVf != lowerWrite.reg)
    {
        const uint32_t latency = decoded.lowerUsage.vfLatency != 0u
                                     ? decoded.lowerUsage.vfLatency
                                     : decoded.lowerUsage.latency;
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((lowerWrite.lanes & laneForComponent(component)) != 0u)
            {
                m_vfReady[lowerWrite.reg][component] = m_cycle + latency;
                pairReadyCeiling = std::max(pairReadyCeiling, m_cycle + latency);
            }
        }
    }

    const VfAccess upperWrite = decoded.upperUsage.vfWrite;
    if (upperWrite.reg != 0u)
    {
        const uint32_t latency = decoded.upperUsage.vfLatency != 0u
                                     ? decoded.upperUsage.vfLatency
                                     : decoded.upperUsage.latency;
        for (uint32_t component = 0; component < 4u; ++component)
        {
            if ((upperWrite.lanes & laneForComponent(component)) != 0u)
            {
                m_vfReady[upperWrite.reg][component] = m_cycle + latency;
                pairReadyCeiling = std::max(pairReadyCeiling, m_cycle + latency);
            }
        }
    }

    if (decoded.lowerUsage.viWrite != 0u)
    {
        const uint64_t viReady = m_cycle + (decoded.lowerUsage.viLatency != 0u ? decoded.lowerUsage.viLatency : decoded.lowerUsage.latency);
        for (uint32_t reg = 1; reg < m_viReady.size(); ++reg)
        {
            if ((decoded.lowerUsage.viWrite & (1u << reg)) != 0u)
                m_viReady[reg] = viReady;
        }
        pairReadyCeiling = std::max(pairReadyCeiling, viReady);
    }
    for (uint32_t component = 0; component < 4u; ++component)
    {
        if ((decoded.upperUsage.accWrite & laneForComponent(component)) != 0u)
        {
            m_accReady[component] = m_cycle + kAccForwardLatency;
            pairReadyCeiling = std::max(pairReadyCeiling, m_cycle + kAccForwardLatency);
        }
    }
    m_readyCeiling = std::max(m_readyCeiling, pairReadyCeiling);
}

VU1Interpreter::InstructionUsage VU1Interpreter::decodeUpperUsage(uint32_t upper) const
{
    InstructionUsage usage;
    usage.pipeline = PipelineFmac;
    usage.latency = kFmacLatency;

    const uint8_t op = static_cast<uint8_t>(upper & 0x3Fu);
    const uint8_t dest = DEST(upper);
    const uint8_t fs = FS(upper);
    const uint8_t ft = FT(upper);
    const uint8_t fd = FD(upper);

    if (op <= 0x2Fu)
    {
        addVfRead(usage, fs, dest);
        addVfWrite(usage, fd, dest);
        if (op <= 0x1Bu)
            addVfRead(usage, ft, laneForComponent(op & 3u));
        else if (op >= 0x28u)
            addVfRead(usage, ft, op == 0x2Eu ? 0xEu : dest);
        if (op == 0x08u || op == 0x09u || op == 0x0Au || op == 0x0Bu ||
            op == 0x0Cu || op == 0x0Du || op == 0x0Eu || op == 0x0Fu ||
            op == 0x21u || op == 0x23u || op == 0x25u || op == 0x27u ||
            op == 0x29u || op == 0x2Du || op == 0x2Eu)
        {
            usage.accRead = dest;
        }
        return usage;
    }

    if (op >= 0x3Cu)
    {
        const uint8_t special = static_cast<uint8_t>((upper & 3u) | ((upper >> 4) & 0x7Cu));
        const bool writesAcc =
            special <= 0x0Fu ||
            (special >= 0x18u && special <= 0x1Cu) ||
            special == 0x1Eu ||
            (special >= 0x20u && special <= 0x2Au) ||
            (special >= 0x2Cu && special <= 0x2Eu);
        if (writesAcc)
        {
            addVfRead(usage, fs, dest);
            if (special <= 0x1Bu)
                addVfRead(usage, ft, laneForComponent(special & 3u));
            else if ((special >= 0x28u && special <= 0x2Eu))
                addVfRead(usage, ft, special == 0x2Eu ? 0xEu : dest);
            usage.accWrite = dest;
            if ((special >= 0x08u && special <= 0x0Fu) ||
                special == 0x21u || special == 0x23u || special == 0x25u ||
                special == 0x27u || special == 0x29u || special == 0x2Du)
            {
                usage.accRead = dest;
            }
        }
        else if (special >= 0x10u && special <= 0x17u)
        {
            addVfRead(usage, fs, dest);
            addVfWrite(usage, ft, dest);
        }
        else if (special == 0x1Du)
        {
            addVfRead(usage, fs, dest);
            addVfWrite(usage, ft, dest);
        }
        else if (special == 0x1Fu)
        {
            addVfRead(usage, fs, 0xEu);
            addVfRead(usage, ft, 0x1u);
            usage.writesClip = true;
        }
        else if (special != 0x2Fu && special != 0x30u)
        {
            usage.reserved = true;
        }
        return usage;
    }

    usage.reserved = true;
    return usage;
}

VU1Interpreter::InstructionUsage VU1Interpreter::decodeLowerUsage(uint32_t lower) const
{
    InstructionUsage usage;
    if (lower == 0u || lower == 0x8000033Cu)
        return usage;

    const uint8_t opHi = static_cast<uint8_t>((lower >> 25) & 0x7Fu);
    const uint8_t vfT = FT(lower);
    const uint8_t vfS = FS(lower);
    const uint8_t viT = VIT(lower);
    const uint8_t viS = VIS(lower);
    const uint8_t viD = VID(lower);
    const uint8_t dest = DEST(lower);
    auto readVi = [&](uint8_t reg)
    {
        if (reg != 0u)
            usage.viRead |= static_cast<uint16_t>(1u << reg);
    };
    auto writeVi = [&](uint8_t reg)
    {
        if (reg != 0u)
            usage.viWrite |= static_cast<uint16_t>(1u << reg);
    };

    switch (opHi)
    {
    case 0x00:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        addVfWrite(usage, vfT, dest);
        return usage;
    case 0x01:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viT);
        addVfRead(usage, vfS, dest);
        return usage;
    case 0x04:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x05:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viS);
        readVi(viT);
        return usage;
    case 0x08:
    case 0x09:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x10:
    case 0x12:
    case 0x13:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.readsClip = true;
        writeVi(1u);
        return usage;
    case 0x11:
        usage.pipeline = PipelineFmac;
        usage.latency = kFmacLatency;
        usage.writesClip = true;
        return usage;
    case 0x14:
    case 0x16:
    case 0x17:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        writeVi(viT);
        return usage;
    case 0x15:
        usage.pipeline = PipelineFmac;
        usage.latency = kFmacLatency;
        return usage;
    case 0x18:
    case 0x1A:
    case 0x1B:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x1C:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.readsClip = true;
        writeVi(viT);
        return usage;
    case 0x20:
        usage.pipeline = PipelineBranch;
        return usage;
    case 0x21:
        usage.pipeline = PipelineBranch;
        usage.latency = 1u;
        writeVi(viT);
        return usage;
    case 0x24:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        return usage;
    case 0x25:
        usage.pipeline = PipelineBranch;
        usage.latency = 1u;
        readVi(viS);
        writeVi(viT);
        return usage;
    case 0x28:
    case 0x29:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        readVi(viT);
        return usage;
    case 0x2C:
    case 0x2D:
    case 0x2E:
    case 0x2F:
        usage.pipeline = PipelineBranch;
        readVi(viS);
        return usage;
    case 0x40:
        break;
    default:
        usage.reserved = true;
        return usage;
    }

    const uint8_t direct = static_cast<uint8_t>(lower & 0x3Fu);
    if (direct == 0x30u || direct == 0x31u || direct == 0x34u || direct == 0x35u)
    {
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        readVi(viT);
        writeVi(viD);
        return usage;
    }
    if (direct == 0x32u)
    {
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viT);
        return usage;
    }
    if (direct < 0x3Cu)
    {
        usage.reserved = true;
        return usage;
    }

    const uint8_t special = static_cast<uint8_t>((lower & 3u) | ((lower >> 4) & 0x7Cu));
    switch (special)
    {
    case 0x30:
    case 0x31:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfRead(usage, vfS, special == 0x31u ? 0xFu : dest);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x34:
    case 0x36:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        usage.viLatency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viS);
        writeVi(viS);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x35:
    case 0x37:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        readVi(viT);
        writeVi(viT);
        addVfRead(usage, vfS, dest);
        break;
    case 0x38:
        usage.pipeline = PipelineFdiv;
        usage.latency = 7u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x39:
        usage.pipeline = PipelineFdiv;
        usage.latency = 7u;
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x3A:
        usage.pipeline = PipelineFdiv;
        usage.latency = 13u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        addVfRead(usage, vfT, laneForComponent((lower >> 23) & 3u));
        break;
    case 0x3B:
        usage.pipeline = PipelineFdiv;
        usage.waitQ = true;
        break;
    case 0x3C:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        usage.delaysNextBranchRead = true;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        writeVi(viT);
        break;
    case 0x3D:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        readVi(viS);
        addVfWrite(usage, vfT, dest);
        break;
    case 0x3E:
        usage.pipeline = PipelineLsu;
        usage.latency = 4u;
        readVi(viS);
        writeVi(viT);
        break;
    case 0x3F:
        usage.pipeline = PipelineLsu;
        usage.latency = 1u;
        readVi(viS);
        readVi(viT);
        break;
    case 0x40:
    case 0x41:
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfWrite(usage, vfT, dest);
        break;
    case 0x42:
    case 0x43:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        break;
    case 0x64:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineFmac;
        usage.latency = 4u;
        addVfWrite(usage, vfT, dest);
        break;
    case 0x68:
    case 0x69:
        usage.pipeline = PipelineIalu;
        usage.latency = 1u;
        writeVi(viT);
        break;
    case 0x6C:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineXgkick;
        usage.latency = 2u;
        readVi(viS);
        break;
    case 0x70:
    case 0x71:
    case 0x72:
    case 0x73:
    case 0x74:
    case 0x75:
    case 0x76:
    case 0x78:
    case 0x79:
    case 0x7A:
    case 0x7C:
    case 0x7D:
    case 0x7E:
        // EFU (PCSX2 LowerOP_T3_xx): ESADD 70, ERSADD 71, ELENG 72, ERLENG 73, EATANxy 74, EATANxz 75, ESUM 76, ESQRT 78,
        // ERSQRT 79, ERCPR 7A, ESIN 7C, EATAN 7D, EEXP 7E (77 is invalid)
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineEfu;
        switch (special)
        {
        case 0x70:
            usage.latency = 11u;
            break;
        case 0x71:
        case 0x72:
        case 0x79:
            usage.latency = 18u;
            break;
        case 0x73:
            usage.latency = 24u;
            break;
        case 0x74:
        case 0x75:
        case 0x7D:
            usage.latency = 54u;
            break;
        case 0x76:
        case 0x78:
        case 0x7A:
            usage.latency = 12u;
            break;
        case 0x7C:
            usage.latency = 29u;
            break;
        case 0x7E:
            usage.latency = 44u;
            break;
        default:
            break;
        }
        if (special >= 0x70u && special <= 0x73u)
            addVfRead(usage, vfS, 0xEu);
        else if (special == 0x74u)
            addVfRead(usage, vfS, 0xCu);
        else if (special == 0x75u)
            addVfRead(usage, vfS, 0xAu);
        else if (special == 0x76u)
            addVfRead(usage, vfS, 0xFu);
        else
            addVfRead(usage, vfS, laneForComponent((lower >> 21) & 3u));
        break;
    case 0x7B:
        if (m_unit == Unit::VU0)
        {
            usage.reserved = true;
            break;
        }
        usage.pipeline = PipelineEfu;
        usage.waitP = true;
        break;
    default:
        usage.reserved = true;
        break;
    }
    return usage;
}

VU1Interpreter::DecodedInstructionPair VU1Interpreter::decodeInstructionPair(const uint8_t *vuCode, uint32_t pc) const
{
    DecodedInstructionPair decoded;
    std::memcpy(&decoded.lower, vuCode + pc, sizeof(decoded.lower));
    std::memcpy(&decoded.upper, vuCode + pc + sizeof(decoded.lower), sizeof(decoded.upper));
    decoded.iBit = (decoded.upper & 0x80000000u) != 0u;
    decoded.eBit = (decoded.upper & 0x40000000u) != 0u;
    decoded.mBit = (decoded.upper & 0x20000000u) != 0u;
    decoded.dBit = (decoded.upper & 0x10000000u) != 0u;
    decoded.tBit = (decoded.upper & 0x08000000u) != 0u;
    decoded.upperUsage = decodeUpperUsage(decoded.upper);
    if (!decoded.iBit)
        decoded.lowerUsage = decodeLowerUsage(decoded.lower);

    const uint8_t upperWriteReg = decoded.upperUsage.vfWrite.reg;
    if (upperWriteReg != 0u && (vfReadLanes(decoded.lowerUsage, upperWriteReg) != 0u || decoded.lowerUsage.vfWrite.reg == upperWriteReg))
    {
        decoded.upperVfShadowReg = upperWriteReg;
        if (decoded.lowerUsage.vfWrite.reg == upperWriteReg)
            decoded.suppressedLowerVf = upperWriteReg;
    }
    return decoded;
}

void VU1Interpreter::rebuildDecodedCodeCache(const uint8_t *vuCode, uint32_t codeSize,
                                             const PS2Memory *memory, uint64_t generation)
{
    const uint32_t pairCount = std::min<uint32_t>(codeSize / 8u, kMaxDecodedPairs);
    for (uint32_t i = 0; i < pairCount; ++i)
        m_decodedCodeCache[i] = decodeInstructionPair(vuCode, i * 8u);

    m_cachedVuCode = vuCode;
    m_cachedMemory = memory;
    m_cachedCodeSize = codeSize;
    m_cachedCodeGeneration = generation;
    m_decodedCodeCacheValid = true;
}

const VU1Interpreter::DecodedInstructionPair *VU1Interpreter::getDecodedInstructionPairForPc(
    const uint8_t *vuCode, uint32_t codeSize, PS2Memory *memory, uint32_t pc)
{
    if ((pc & 7u) != 0u)
    {
        m_decodeScratch = decodeInstructionPair(vuCode, pc);
        return &m_decodeScratch;
    }

    const bool trackedVu1Code = memory != nullptr &&
                                ((m_unit == Unit::VU1 && vuCode == memory->getVU1Code()) ||
                                 (m_unit == Unit::VU0 && vuCode == memory->getVU0Code()));
    if (!trackedVu1Code)
    {
        m_decodeScratch = decodeInstructionPair(vuCode, pc);
        return &m_decodeScratch;
    }

    const uint64_t generation = m_unit == Unit::VU1 ? memory->getVU1CodeGeneration() : memory->getVU0CodeGeneration();
    if (!m_decodedCodeCacheValid ||
        m_cachedVuCode != vuCode ||
        m_cachedMemory != memory ||
        m_cachedCodeSize != codeSize ||
        m_cachedCodeGeneration != generation)
    {
        rebuildDecodedCodeCache(vuCode, codeSize, memory, generation);
    }
    const uint32_t pairIndex = pc / 8u;
    if (pairIndex >= kMaxDecodedPairs)
    {
        m_decodeScratch = decodeInstructionPair(vuCode, pc);
        return &m_decodeScratch;
    }
    return &m_decodedCodeCache[pairIndex];
}

void VU1Interpreter::reportReservedInstruction(bool upper, uint32_t instruction)
{
    RUNTIME_ERROR(
        "[VU" << (m_unit == Unit::VU1 ? "1" : "0")
              << " reserved " << (upper ? "upper" : "lower")
              << "] cycle=" << m_cycle
              << " pc=0x" << std::hex << m_state.pc
              << " instruction=0x" << instruction
              << std::dec << '\n');
    m_stopRequested = true;
}

void VU1Interpreter::execute(uint8_t *vuCode, uint32_t codeSize,
                             uint8_t *vuData, uint32_t dataSize,
                             GS &gs, PS2Memory *memory,
                             uint32_t startPC, uint32_t top, uint32_t itop,
                             uint32_t maxCycles)
{
    resetScheduler();
    m_state.pc = startPC & microAddressMask();
    m_state.ebit = false;
    m_state.haltAfterDelaySlot = false;
    m_state.stoppedByD = false;
    m_state.stoppedByT = false;
    m_state.top = top;
    m_state.itop = itop;
    m_state.branchPending = false;
    m_state.branchTarget = 0;
    m_state.branchDelay = 0;
    m_state.vf[0][0] = 0.0f;
    m_state.vf[0][1] = 0.0f;
    m_state.vf[0][2] = 0.0f;
    m_state.vf[0][3] = 1.0f;
    if (vuStatEnabled())
        g_vuExecuteCalls.fetch_add(1u, std::memory_order_relaxed);
    run(vuCode, codeSize, vuData, dataSize, gs, memory, maxCycles);
}

void VU1Interpreter::resume(uint8_t *vuCode, uint32_t codeSize,
                            uint8_t *vuData, uint32_t dataSize,
                            GS &gs, PS2Memory *memory,
                            uint32_t top, uint32_t itop, uint32_t maxCycles)
{
    m_state.top = top;
    m_state.itop = itop;
    m_state.stoppedByD = false;
    m_state.stoppedByT = false;
    if (vuStatEnabled())
        g_vuResumeCalls.fetch_add(1u, std::memory_order_relaxed);
    run(vuCode, codeSize, vuData, dataSize, gs, memory, maxCycles);
}

void VU1Interpreter::run(uint8_t *vuCode, uint32_t codeSize,
                         uint8_t *vuData, uint32_t dataSize,
                         GS &gs, PS2Memory *memory, uint32_t maxCycles)
{
    ps2x::profile::Scope vuScope(ps2x::profile::Category::Vu1);

    const bool statEnabled = vuStatEnabled();
    const bool callTrace = vuCallTraceEnabled();
    const uint64_t statEntryCycle = m_cycle;
    const uint32_t statEntryPc = m_state.pc;
    bool entryCodeNonZero = false;
    if (callTrace && statEntryPc + 8u <= codeSize)
    {
        for (uint32_t i = 0; i < 8u; ++i)
        {
            if (vuCode[statEntryPc + i] != 0u)
            {
                entryCodeNonZero = true;
                break;
            }
        }
    }
    const auto statEntryTime = statEnabled ? std::chrono::steady_clock::now()
                                           : std::chrono::steady_clock::time_point{};
    uint32_t traceBudget = 0u;
    if (statEntryPc == vuWatchPc())
    {
        // Only trace the first few matching calls ever — the loop body repeats,
        // so a handful of calls is enough and keeps the log sane.
        static std::atomic<uint32_t> tracedCalls{0u};
        if (tracedCalls.fetch_add(1u, std::memory_order_relaxed) < 3u)
            traceBudget = 1200u;
    }

    m_activeVuData = vuData;
    m_activeVuDataSize = dataSize;
    m_activeGs = &gs;
    m_activeMemory = memory;

    const int previousRoundingMode = std::fegetround();
    const bool useVuRounding = std::fesetround(FE_TOWARDZERO) == 0;
    const uint64_t budgetEnd = m_cycle + maxCycles;
    bool programEnded = false;
    while (m_cycle < budgetEnd && !m_stopRequested)
    {
        commitReadyPipelines();
        if (m_state.pc + 8u > codeSize)
            break;

        const DecodedInstructionPair *decodedPtr = getDecodedInstructionPairForPc(vuCode, codeSize, memory, m_state.pc);
        const DecodedInstructionPair &decoded = *decodedPtr;
        if (traceBudget != 0u)
        {
            --traceBudget;
            std::fprintf(stderr, "[vuw] pc=0x%04x up=0x%08x lo=0x%08x\n",
                         m_state.pc, decoded.upper, decoded.lower);
        }
        if (decoded.upperUsage.reserved || decoded.lowerUsage.reserved)
        {
            reportReservedInstruction(decoded.upperUsage.reserved, decoded.upperUsage.reserved ? decoded.upper : decoded.lower);
            break;
        }

        uint64_t readyCycle = calculatePairReadyCycle(decoded);
        while (readyCycle > m_cycle)
        {
            if (readyCycle >= budgetEnd)
            {
                advanceTo(budgetEnd);
                break;
            }
            advanceTo(readyCycle);
            readyCycle = calculatePairReadyCycle(decoded);
        }
        if (m_cycle >= budgetEnd)
            break;

        uint8_t writtenVi = 0u;
        int32_t oldVi = 0;
        if (decoded.lowerUsage.viWrite != 0u)
        {
            for (uint32_t reg = 1; reg < 16u; ++reg)
            {
                if ((decoded.lowerUsage.viWrite & (1u << reg)) != 0u)
                {
                    writtenVi = static_cast<uint8_t>(reg);
                    oldVi = m_state.vi[reg];
                    break;
                }
            }
        }

        const VfAccess upperWrite = decoded.upperUsage.vfWrite;
        const VfAccess lowerWrite = decoded.lowerUsage.vfWrite;
        const bool hasUpperWrite = upperWrite.reg != 0u;
        const bool hasLowerWrite = lowerWrite.reg != 0u && decoded.suppressedLowerVf != lowerWrite.reg;
        const bool hasDistinctLowerWrite = hasLowerWrite && (!hasUpperWrite || lowerWrite.reg != upperWrite.reg);
        float oldUpperVf[4]{};
        float newUpperVf[4]{};
        float oldLowerVf[4]{};
        float newLowerVf[4]{};
        float oldAcc[4]{};
        float newAcc[4]{};
        if (hasUpperWrite)
            std::memcpy(oldUpperVf, m_state.vf[upperWrite.reg], sizeof(oldUpperVf));
        if (hasDistinctLowerWrite)
            std::memcpy(oldLowerVf, m_state.vf[lowerWrite.reg], sizeof(oldLowerVf));
        if (decoded.upperUsage.accWrite != 0u)
            std::memcpy(oldAcc, m_state.acc, sizeof(oldAcc));

        const uint64_t execStartNs = statEnabled
                                         ? static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                               std::chrono::steady_clock::now().time_since_epoch()).count())
                                         : 0u;
        if (decoded.iBit)
        {
            execUpper(decoded.upper);
            float immediate = 0.0f;
            std::memcpy(&immediate, &decoded.lower, sizeof(immediate));
            m_state.i = normalizeOperand(immediate);
        }
        else if (decoded.upperVfShadowReg != 0u)
        {
            float oldVf[4]{};
            float upperVf[4]{};
            std::memcpy(oldVf,
                        m_state.vf[decoded.upperVfShadowReg],
                        sizeof(oldVf));
            execUpper(decoded.upper);
            std::memcpy(upperVf,
                        m_state.vf[decoded.upperVfShadowReg],
                        sizeof(upperVf));
            std::memcpy(m_state.vf[decoded.upperVfShadowReg],
                        oldVf,
                        sizeof(oldVf));
            execLower(decoded.lower, vuData, dataSize, gs, memory, decoded.upper);
            std::memcpy(m_state.vf[decoded.upperVfShadowReg],
                        upperVf,
                        sizeof(upperVf));
        }
        else
        {
            execUpper(decoded.upper);
            // vf0 is constant. Microcode uses it as a discard destination to keep
            // only the MAC flags, so the lower instruction must still read (0,0,0,1).
            m_state.vf[0][0] = 0.0f;
            m_state.vf[0][1] = 0.0f;
            m_state.vf[0][2] = 0.0f;
            m_state.vf[0][3] = 1.0f;
            execLower(decoded.lower, vuData, dataSize, gs, memory, decoded.upper);
        }
        if (statEnabled)
        {
            g_vuExecNs.fetch_add(
                static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::steady_clock::now().time_since_epoch()).count()) -
                    execStartNs,
                std::memory_order_relaxed);
        }

        m_viBranchBackupValid = false;

        if (hasUpperWrite)
        {
            std::memcpy(newUpperVf, m_state.vf[upperWrite.reg], sizeof(newUpperVf));
            std::memcpy(m_state.vf[upperWrite.reg], oldUpperVf, sizeof(oldUpperVf));
            const uint32_t latency =
                decoded.upperUsage.vfLatency != 0u
                    ? decoded.upperUsage.vfLatency
                    : decoded.upperUsage.latency;
            queueVfWrite(upperWrite.reg, upperWrite.lanes, newUpperVf, latency);
        }
        if (hasDistinctLowerWrite)
        {
            std::memcpy(newLowerVf, m_state.vf[lowerWrite.reg], sizeof(newLowerVf));
            std::memcpy(m_state.vf[lowerWrite.reg], oldLowerVf, sizeof(oldLowerVf));
            const uint32_t latency = decoded.lowerUsage.vfLatency != 0u
                                         ? decoded.lowerUsage.vfLatency
                                         : decoded.lowerUsage.latency;
            queueVfWrite(lowerWrite.reg, lowerWrite.lanes, newLowerVf, latency);
        }
        if (decoded.upperUsage.accWrite != 0u)
        {
            std::memcpy(newAcc, m_state.acc, sizeof(newAcc));
            std::memcpy(m_state.acc, oldAcc, sizeof(oldAcc));
            // ACC is forwarded to the next upper instruction. Its arithmetic
            // flags still use the normal four-cycle FMAC timeline.
            queueAccWrite(decoded.upperUsage.accWrite, newAcc,
                          kAccForwardLatency);
        }
        if (writtenVi != 0u)
        {
            const int32_t newVi = m_state.vi[writtenVi];
            m_state.vi[writtenVi] = oldVi;
            const uint32_t latency =
                decoded.lowerUsage.viLatency != 0u
                    ? decoded.lowerUsage.viLatency
                    : decoded.lowerUsage.latency;
            queueViWrite(writtenVi, newVi, latency);
        }

        markPairWrites(decoded);
        if (writtenVi != 0u && decoded.lowerUsage.delaysNextBranchRead)
            recordViWriteForBranch(writtenVi, oldVi);

        m_state.vf[0][0] = 0.0f;
        m_state.vf[0][1] = 0.0f;
        m_state.vf[0][2] = 0.0f;
        m_state.vf[0][3] = 1.0f;
        m_state.vi[0] = 0;

        uint32_t nextPc = m_state.pc + 8u;
        if (nextPc >= codeSize)
            nextPc = 0u;
        m_state.pc = nextPc;

        if (m_state.branchPending)
        {
            if (m_state.branchDelay == 0u)
            {
                m_state.pc = m_state.branchTarget & microAddressMask();
                m_state.branchPending = false;
            }
            else
            {
                --m_state.branchDelay;
            }
        }

        const bool dHalt = decoded.dBit && m_state.dBitEnabled;
        const bool tHalt = decoded.tBit && m_state.tBitEnabled;
        const bool haltBit = dHalt || tHalt;
        const bool haltBranch = haltBit && decoded.lowerUsage.pipeline == PipelineBranch;

        if (m_state.haltAfterDelaySlot)
        {
            m_state.stoppedByD = m_pendingHaltD;
            m_state.stoppedByT = m_pendingHaltT;
            programEnded = true;
        }
        else if (m_state.ebit)
            programEnded = true;
        else if (haltBit && !haltBranch)
        {
            m_state.stoppedByD = dHalt;
            m_state.stoppedByT = tHalt;
            programEnded = true;
        }
        else if (decoded.eBit)
            m_state.ebit = true;
        else if (haltBranch)
        {
            m_state.haltAfterDelaySlot = true;
            m_pendingHaltD = dHalt;
            m_pendingHaltT = tHalt;
        }

        advanceOneCycle();
        if (programEnded)
            break;
    }

    if (programEnded)
    {
        flushPipelines();
        m_state.ebit = false;
        m_state.haltAfterDelaySlot = false;
        m_pendingHaltD = false;
        m_pendingHaltT = false;
    }
    m_state.cycles = m_cycle;
    if (useVuRounding && previousRoundingMode != -1)
        std::fesetround(previousRoundingMode);

    if (statEnabled)
    {
        g_vuRunCalls.fetch_add(1u, std::memory_order_relaxed);
        g_vuRunCycles.fetch_add(m_cycle - statEntryCycle, std::memory_order_relaxed);
        const uint64_t elapsedNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - statEntryTime).count());
        g_vuRunNs.fetch_add(elapsedNs, std::memory_order_relaxed);
        if (programEnded)
            g_vuEnded.fetch_add(1u, std::memory_order_relaxed);
        else if (!m_stopRequested && m_cycle >= budgetEnd)
        {
            g_vuExhausted.fetch_add(1u, std::memory_order_relaxed);
            g_vuLastExhaustPc.store(m_state.pc, std::memory_order_relaxed);
        }
        else
            g_vuOther.fetch_add(1u, std::memory_order_relaxed);
        g_vuEntryPcCounts[statEntryPc] += 1u;
        vuStatReport();
    }

    if (callTrace)
    {
        std::fprintf(stderr,
                     "[vu1call] entry=0x%04x exit=0x%04x cycles=%llu ended=%d "
                     "stopD=%d stopT=%d codeNz=%d\n",
                     statEntryPc, m_state.pc,
                     static_cast<unsigned long long>(m_cycle - statEntryCycle),
                     programEnded ? 1 : 0,
                     m_state.stoppedByD ? 1 : 0, m_state.stoppedByT ? 1 : 0,
                     entryCodeNonZero ? 1 : 0);
    }
}
