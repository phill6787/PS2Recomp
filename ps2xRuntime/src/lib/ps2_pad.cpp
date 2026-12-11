#include "runtime/ps2_pad.h"
#include "runtime/ps2_wheel.h"
#include "ps2_host_backend.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace
{
    // PS2X_PAD_LOG=1 prints the host controller the runtime actually sees (name, axes,
    // buttons) so "the game ignores my pad" can be separated from "raylib never saw it".
    bool padLogEnabled()
    {
        static const bool enabled = []()
        {
            const char *value = std::getenv("PS2X_PAD_LOG");
            return value != nullptr && value[0] != '\0' && value[0] != '0';
        }();
        return enabled;
    }

    bool isVirtualPadName(const char *name)
    {
        if (name == nullptr)
            return false;
        std::string lower(name);
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return lower.find("vjoy") != std::string::npos ||
               lower.find("virtual") != std::string::npos ||
               lower.find("vigem") != std::string::npos;
    }

    // A machine with vJoy/other virtual pads often exposes them at slot 0, which would
    // hide the real controller. PS2X_PAD_INDEX pins one; otherwise skip virtual pads.
    int findFirstGamepadIndex()
    {
        static const int configured = []()
        {
            const char *value = std::getenv("PS2X_PAD_INDEX");
            return (value != nullptr && value[0] != '\0') ? std::atoi(value) : -1;
        }();
        if (configured >= 0 && configured < 4 && IsGamepadAvailable(configured))
            return configured;

        int fallback = -1;
        for (int i = 0; i < 4; ++i)
        {
            if (!IsGamepadAvailable(i))
                continue;
            if (!isVirtualPadName(GetGamepadName(i)))
                return i;
            if (fallback < 0)
                fallback = i;
        }
        return fallback;
    }

    void logPadState(int port, int slot, int gamepad, uint16_t buttons, const uint8_t *data)
    {
        static auto lastLog = std::chrono::steady_clock::now();
        static uint16_t lastButtons = 0xFFFFu;
        static int lastGamepad = -2;
        const auto now = std::chrono::steady_clock::now();
        const bool changed = buttons != lastButtons || gamepad != lastGamepad;
        if (!changed && (now - lastLog) < std::chrono::seconds(1))
            return;
        lastLog = now;
        lastButtons = buttons;
        lastGamepad = gamepad;

        std::string names;
        int gamepadCount = 0;
        for (int i = 0; i < 4; ++i)
        {
            if (!IsGamepadAvailable(i))
                continue;
            ++gamepadCount;
            const char *name = GetGamepadName(i);
            names += " [";
            names += static_cast<char>('0' + i);
            names += ':';
            names += (name != nullptr) ? name : "?";
            names += ']';
        }

        const char *name = (gamepad >= 0) ? GetGamepadName(gamepad) : "(none)";
        std::fprintf(stderr,
                     "[padlog] port=%d slot=%d pads=%d%s selected=%d name='%s' axes=%d "
                     "btns=0x%04x lx=%u ly=%u rx=%u ry=%u\n",
                     port, slot, gamepadCount, names.c_str(), gamepad, name ? name : "(null)",
                     (gamepad >= 0) ? GetGamepadAxisCount(gamepad) : 0,
                     static_cast<unsigned>(buttons),
                     static_cast<unsigned>(data[6]), static_cast<unsigned>(data[7]),
                     static_cast<unsigned>(data[4]), static_cast<unsigned>(data[5]));
    }

    constexpr uint8_t kPadAnalogMarker = 0x73;
    constexpr uint8_t kPadStickCenter = 0x80;

    constexpr uint16_t PAD_LEFT = 0x0080u;
    constexpr uint16_t PAD_DOWN = 0x0040u;
    constexpr uint16_t PAD_RIGHT = 0x0020u;
    constexpr uint16_t PAD_UP = 0x0010u;
    constexpr uint16_t PAD_START = 0x0008u;
    constexpr uint16_t PAD_R3 = 0x0004u;
    constexpr uint16_t PAD_L3 = 0x0002u;
    constexpr uint16_t PAD_SELECT = 0x0001u;
    constexpr uint16_t PAD_SQUARE = 0x8000u;
    constexpr uint16_t PAD_CROSS = 0x4000u;
    constexpr uint16_t PAD_CIRCLE = 0x2000u;
    constexpr uint16_t PAD_TRIANGLE = 0x1000u;
    constexpr uint16_t PAD_R1 = 0x0800u;
    constexpr uint16_t PAD_L1 = 0x0400u;
    constexpr uint16_t PAD_R2 = 0x0200u;
    constexpr uint16_t PAD_L2 = 0x0100u;
}

bool PSPadBackend::readState(int port, int slot, uint8_t *data, size_t size)
{
    if (!data || size < 32)
        return false;

    std::memset(data, 0, 32);
    data[0] = 0x01;
    data[1] = kPadAnalogMarker;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = data[5] = data[6] = data[7] = kPadStickCenter;

    uint16_t btns = 0xFFFFu;
    const int kGamepad = findFirstGamepadIndex();
    const bool useGamepad = (kGamepad >= 0);
    auto clearBit = [&btns](uint16_t mask)
    { btns &= ~mask; };

    if (useGamepad)
    {
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_UP))
            clearBit(PAD_UP);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_DOWN))
            clearBit(PAD_DOWN);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_LEFT))
            clearBit(PAD_LEFT);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_RIGHT))
            clearBit(PAD_RIGHT);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_DOWN))
            clearBit(PAD_CROSS);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_RIGHT))
            clearBit(PAD_CIRCLE);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_LEFT))
            clearBit(PAD_SQUARE);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_UP))
            clearBit(PAD_TRIANGLE);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_TRIGGER_1))
            clearBit(PAD_L1);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_TRIGGER_1))
            clearBit(PAD_R1);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_TRIGGER_2))
            clearBit(PAD_L2);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_TRIGGER_2))
            clearBit(PAD_R2);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_MIDDLE_RIGHT))
            clearBit(PAD_START);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_MIDDLE_LEFT))
            clearBit(PAD_SELECT);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_THUMB))
            clearBit(PAD_L3);
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_THUMB))
            clearBit(PAD_R3);

        float lx = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_LEFT_X);
        float ly = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_LEFT_Y);
        float rx = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_RIGHT_X);
        float ry = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_RIGHT_Y);
        data[6] = static_cast<uint8_t>(128 + lx * 127);
        data[7] = static_cast<uint8_t>(128 + ly * 127);
        data[4] = static_cast<uint8_t>(128 + rx * 127);
        data[5] = static_cast<uint8_t>(128 + ry * 127);
    }
    else
    {
        if (IsKeyDown(KEY_UP) || IsKeyDown(KEY_W))
            clearBit(PAD_UP);
        if (IsKeyDown(KEY_DOWN) || IsKeyDown(KEY_S))
            clearBit(PAD_DOWN);
        if (IsKeyDown(KEY_LEFT) || IsKeyDown(KEY_A))
            clearBit(PAD_LEFT);
        if (IsKeyDown(KEY_RIGHT) || IsKeyDown(KEY_D))
            clearBit(PAD_RIGHT);
        if (IsKeyDown(KEY_X) || IsKeyDown(KEY_SPACE))
            clearBit(PAD_CROSS);
        if (IsKeyDown(KEY_C) || IsKeyDown(KEY_ESCAPE))
            clearBit(PAD_CIRCLE);
        if (IsKeyDown(KEY_Z) || IsKeyDown(KEY_KP_0))
            clearBit(PAD_SQUARE);
        if (IsKeyDown(KEY_V) || IsKeyDown(KEY_KP_1))
            clearBit(PAD_TRIANGLE);
        if (IsKeyDown(KEY_Q))
            clearBit(PAD_L1);
        if (IsKeyDown(KEY_E))
            clearBit(PAD_R1);
        if (IsKeyDown(KEY_LEFT_SHIFT))
            clearBit(PAD_L2);
        if (IsKeyDown(KEY_RIGHT_SHIFT))
            clearBit(PAD_R2);
        if (IsKeyDown(KEY_ENTER))
            clearBit(PAD_START);
        if (IsKeyDown(KEY_TAB))
            clearBit(PAD_SELECT);
    }

    // PS2X_PAD_AUTOSTART=<seconds> injects a START press for 0.3 s every 2.5 s after
    // the delay. Used by scripted runs to walk past a title/"press start" screen.
    {
        static const double s_autoStartDelay = []() -> double
        {
            const char *value = std::getenv("PS2X_PAD_AUTOSTART");
            if (!value || value[0] == '\0')
                return -1.0;
            return std::atof(value);
        }();
        if (s_autoStartDelay >= 0.0)
        {
            const double t = GetTime() - s_autoStartDelay;
            if (t >= 0.0 && std::fmod(t, 2.5) < 0.3)
                clearBit(PAD_START);
        }
    }

    data[2] = static_cast<uint8_t>(btns & 0xFF);
    data[3] = static_cast<uint8_t>(btns >> 8);

    if (padLogEnabled())
    {
        logPadState(port, slot, kGamepad, btns, data);
    }

    return true;
}

namespace
{
    void writeLe16(uint8_t *p, uint16_t v)
    {
        p[0] = static_cast<uint8_t>(v & 0xFF);
        p[1] = static_cast<uint8_t>(v >> 8);
    }

    uint16_t trigToU16(float v)
    {
        if (v <= -1.0f)
            return 0;
        float n = (v + 1.0f) * 0.5f;
        if (n < 0.0f)
            n = 0.0f;
        if (n > 1.0f)
            n = 1.0f;
        return static_cast<uint16_t>(n * 65535.0f);
    }
}

// Build a 24-byte LGDEV input record:
//   +0x00 u16 status (0 = valid)
//   +0x02 s16 steering
//   +0x0E u16 accelerator
//   +0x10 u16 brake
//   +0x12 u8  extra button selector (0xFF = none)
//   +0x14 u32 input button bits
bool PS2ReadLgdevRecord(uint8_t *out24)
{
    if (!out24)
        return false;

    std::memset(out24, 0, 24);

    const int kGamepad = findFirstGamepadIndex();
    int16_t steer = 0;
    uint16_t accel = 0;
    uint16_t brake = 0;
    uint32_t buttons = 0;

    // Record button bits -> game button table (0x48D168) mapping.
    constexpr uint32_t BTN_CROSS = 1u << 0;
    constexpr uint32_t BTN_SQUARE = 1u << 1;
    constexpr uint32_t BTN_L3 = 1u << 25;
    constexpr uint32_t BTN_R3 = 1u << 22;
    constexpr uint32_t BTN_START = 1u << 23;
    constexpr uint32_t BTN_SELECT = 1u << 24;
    constexpr uint32_t BTN_UP = 1u << 19;
    constexpr uint32_t BTN_RIGHT = 1u << 18;
    constexpr uint32_t BTN_DOWN = 1u << 16;
    constexpr uint32_t BTN_LEFT = 1u << 17;
    constexpr uint32_t BTN_L2 = 1u << 21;
    constexpr uint32_t BTN_R2 = 1u << 26;
    constexpr uint32_t BTN_L1 = 1u << 27;
    constexpr uint32_t BTN_R1 = 1u << 20;
    constexpr uint32_t BTN_TRIANGLE = 1u << 29;
    constexpr uint32_t BTN_CIRCLE = 1u << 28;

    if (kGamepad >= 0)
    {
        float sx = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_LEFT_X);
        if (sx < -1.0f)
            sx = -1.0f;
        if (sx > 1.0f)
            sx = 1.0f;
        steer = static_cast<int16_t>(sx * 32767.0f);

        const float rt = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_RIGHT_TRIGGER);
        const float lt = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_LEFT_TRIGGER);
        const float ly = GetGamepadAxisMovement(kGamepad, GAMEPAD_AXIS_LEFT_Y);

        // Prefer trigger axes; some wheels expose pedals on the Y axis instead.
        uint16_t accelTrig = trigToU16(rt);
        uint16_t brakeTrig = trigToU16(lt);
        uint16_t accelStick = (ly < 0.0f) ? static_cast<uint16_t>(-ly * 65535.0f) : 0;
        uint16_t brakeStick = (ly > 0.0f) ? static_cast<uint16_t>(ly * 65535.0f) : 0;
        accel = accelTrig > accelStick ? accelTrig : accelStick;
        brake = brakeTrig > brakeStick ? brakeTrig : brakeStick;

        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_UP))
            buttons |= BTN_UP;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_DOWN))
            buttons |= BTN_DOWN;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_LEFT))
            buttons |= BTN_LEFT;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_FACE_RIGHT))
            buttons |= BTN_RIGHT;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_DOWN))
            buttons |= BTN_CROSS;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_RIGHT))
            buttons |= BTN_CIRCLE;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_LEFT))
            buttons |= BTN_SQUARE;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_FACE_UP))
            buttons |= BTN_TRIANGLE;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_TRIGGER_1))
            buttons |= BTN_L1;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_TRIGGER_1))
            buttons |= BTN_R1;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_TRIGGER_2))
            buttons |= BTN_L2;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_TRIGGER_2))
            buttons |= BTN_R2;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_MIDDLE_RIGHT))
            buttons |= BTN_START;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_MIDDLE_LEFT))
            buttons |= BTN_SELECT;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_LEFT_THUMB))
            buttons |= BTN_L3;
        if (IsGamepadButtonDown(kGamepad, GAMEPAD_BUTTON_RIGHT_THUMB))
            buttons |= BTN_R3;
    }
    else
    {
        float steerF = 0.0f;
        if (IsKeyDown(KEY_LEFT) || IsKeyDown(KEY_A))
            steerF -= 1.0f;
        if (IsKeyDown(KEY_RIGHT) || IsKeyDown(KEY_D))
            steerF += 1.0f;
        steer = static_cast<int16_t>(steerF * 32767.0f);

        if (IsKeyDown(KEY_W) || IsKeyDown(KEY_UP))
            accel = 65535;
        if (IsKeyDown(KEY_S) || IsKeyDown(KEY_DOWN))
            brake = 65535;

        if (IsKeyDown(KEY_SPACE) || IsKeyDown(KEY_X))
            buttons |= BTN_CROSS;
        if (IsKeyDown(KEY_ENTER))
            buttons |= BTN_START;
    }

    writeLe16(out24 + 0x02, static_cast<uint16_t>(steer));
    writeLe16(out24 + 0x0E, accel);
    writeLe16(out24 + 0x10, brake);
    out24[0x12] = 0xFF; // no extra fixed button selection
    out24[0x14] = static_cast<uint8_t>(buttons & 0xFFu);
    out24[0x15] = static_cast<uint8_t>((buttons >> 8) & 0xFFu);
    out24[0x16] = static_cast<uint8_t>((buttons >> 16) & 0xFFu);
    out24[0x17] = static_cast<uint8_t>((buttons >> 24) & 0xFFu);
    return true;
}
