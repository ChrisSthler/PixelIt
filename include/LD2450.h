#pragma once
#include <stdint.h>
#include <math.h>

// HLK-LD2450 24 GHz mmWave radar: platform-independent frame decoder.
// The sensor streams fixed 30-byte reports (about 10 per second):
//   AA FF 03 00 | 3 x target (8 bytes) | 55 CC
// Each target: x (mm), y (mm), speed (cm/s) as sign-magnitude int16 where
// bit 15 set means positive, followed by the distance resolution (mm).
// An all-zero target slot is empty. Fixed storage only; no allocation.

struct LD2450Target
{
    int16_t x = 0;           // mm, negative = left of the sensor axis
    int16_t y = 0;           // mm, distance in front of the sensor
    int16_t speed = 0;       // cm/s, negative = approaching
    uint16_t resolution = 0; // mm
    bool valid = false;

    uint16_t distance() const
    {
        const float d = sqrtf(float(x) * float(x) + float(y) * float(y));
        return d > 65535.0f ? 65535 : uint16_t(d + 0.5f);
    }

    // Angle in degrees from the sensor axis, negative = left.
    int16_t angle() const
    {
        if (!valid || y == 0) return 0;
        return int16_t(lroundf(atan2f(float(x), float(y)) * 57.29578f));
    }
};

class LD2450Parser
{
public:
    static constexpr uint8_t FrameSize = 30;
    static constexpr uint8_t MaxTargets = 3;

    LD2450Target targets[MaxTargets];
    uint32_t frames = 0;
    uint32_t errors = 0;

    // Feed one received byte. Returns true when a complete frame was decoded
    // into `targets`. Invalid frames are counted and never alter `targets`.
    bool push(uint8_t value)
    {
        static const uint8_t header[4] = {0xAA, 0xFF, 0x03, 0x00};
        if (length < 4)
        {
            if (value == header[length])
            {
                buffer[length++] = value;
            }
            else
            {
                if (length) ++errors;
                length = value == header[0] ? 1 : 0;
                if (length) buffer[0] = value;
            }
            return false;
        }
        buffer[length++] = value;
        if (length < FrameSize) return false;
        length = 0;
        if (buffer[28] != 0x55 || buffer[29] != 0xCC)
        {
            ++errors;
            return false;
        }
        for (uint8_t i = 0; i < MaxTargets; ++i)
        {
            const uint8_t *p = buffer + 4 + i * 8;
            bool empty = true;
            for (uint8_t b = 0; b < 8; ++b)
                if (p[b]) empty = false;
            LD2450Target &t = targets[i];
            t.x = Decode(uint16_t(p[0] | (p[1] << 8)));
            t.y = Decode(uint16_t(p[2] | (p[3] << 8)));
            t.speed = Decode(uint16_t(p[4] | (p[5] << 8)));
            t.resolution = uint16_t(p[6] | (p[7] << 8));
            t.valid = !empty;
        }
        ++frames;
        return true;
    }

    static int16_t Decode(uint16_t raw)
    {
        const int16_t magnitude = int16_t(raw & 0x7FFF);
        return (raw & 0x8000) ? magnitude : int16_t(-magnitude);
    }

private:
    uint8_t buffer[FrameSize] = {};
    uint8_t length = 0;
};
