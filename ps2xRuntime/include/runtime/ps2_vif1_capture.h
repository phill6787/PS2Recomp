#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// PS2X_VIF1_DUMP=<dir> diagnostics for the movie/VIF1 investigation.
//
// The DMA walker materialises a VIF1 chain (including CHCR.TTE tag bytes) before
// the interpreter sees it, so this module keeps the last few transfers verbatim
// and writes them out when XGKICK aborts. The dump can be replayed by
// ps2xTest (ps2_vif1_replay_tests.cpp) instead of re-running the game.
//
// Kept in its own header so guest-translation units (which include
// ps2_runtime.h -> ps2_memory.h) never see it.
namespace ps2x_vif1_capture
{
    struct Regs
    {
        uint32_t base = 0u;
        uint32_t ofst = 0u;
        uint32_t tops = 0u;
        uint32_t itop = 0u;
        uint32_t top = 0u;
        uint32_t itops = 0u;
        uint32_t stat = 0u;
        uint32_t mode = 0u;
        uint32_t cycle = 0u;
        uint32_t mask = 0u;
        uint32_t code = 0u;
        uint32_t num = 0u;
        uint8_t row[16] = {};
        uint8_t col[16] = {};
    };

    struct Stats
    {
        uint64_t transfers = 0u;
        uint64_t bytesRecorded = 0u;
        uint64_t bytesProcessed = 0u;
        uint64_t leftoverBytes = 0u;
        uint64_t tags[8] = {};
        uint64_t tagQwc[8] = {};
        uint64_t stalls = 0u;
        uint64_t unknownOpcodes = 0u;
        uint64_t gifSubmits[4] = {};
        uint64_t gifBytes[4] = {};
        uint64_t gifCompletes[4] = {};
        uint64_t gifMaxQueue = 0u;
        // Unknown VIFcode counts bucketed by the low 7 bits of the opcode.
        uint64_t unknown[128] = {};
    };

    bool enabled();
    Stats stats();
    std::string summary();
    void reset();

    void recordTransfer(const Regs &regs, const uint8_t *data, uint32_t sizeBytes);
    void recordProcessed(uint32_t sizeBytes, uint32_t leftoverBytes);
    void recordTag(uint32_t id, uint32_t qwc);
    void recordStall(const char *reason);
    void recordUnknownOpcode(uint32_t opcode);
    void recordGifSubmit(int pathId, uint32_t sizeBytes, size_t queueDepth);
    void recordGifComplete(int pathId, uint32_t sizeBytes);

    // Writes the retained transfers (vif1_NNN.bin), the failing kick and VU1
    // data snapshot (kick.bin) and a text summary into PS2X_VIF1_DUMP.
    // kickByteOffset is the byte offset into VU1 data memory where XGKICK
    // started reading.
    bool dump(const char *reason, uint32_t kickByteOffset, const uint8_t *vuData,
              uint32_t vuDataSize);

    // Read-side API for the replay test. Both loaders return false when the
    // directory or the expected files are absent.
    struct TransferFile
    {
        uint64_t sequence = 0u;
        Regs regs;
        std::vector<uint8_t> data;
    };

    struct KickFile
    {
        uint32_t kickByteOffset = 0u;
        uint32_t vuDataSize = 0u;
        std::string reason;
        std::vector<uint8_t> vuData;
    };

    bool loadDump(const char *dir, std::vector<TransferFile> &transfers, KickFile &kick);
}
