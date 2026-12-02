#!/usr/bin/env python3
"""Host tests for the HLK-LD2450 radar frame decoder (include/LD2450.h)."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]

program = r'''
#include <cassert>
#include <vector>
#include "LD2450.h"

static std::vector<uint8_t> frame(const int t[3][4])
{
    std::vector<uint8_t> f = {0xAA, 0xFF, 0x03, 0x00};
    for (int i = 0; i < 3; ++i)
    {
        for (int k = 0; k < 3; ++k)
        {
            const int v = t[i][k];
            // Sign-magnitude: bit 15 set means positive.
            uint16_t raw = v >= 0 ? uint16_t(0x8000 | v) : uint16_t(-v);
            if (t[i][0] == 0 && t[i][1] == 0 && t[i][2] == 0 && t[i][3] == 0) raw = 0;
            f.push_back(raw & 0xFF);
            f.push_back(raw >> 8);
        }
        f.push_back(t[i][3] & 0xFF);
        f.push_back(t[i][3] >> 8);
    }
    f.push_back(0x55);
    f.push_back(0xCC);
    return f;
}

static int feed(LD2450Parser &p, const std::vector<uint8_t> &bytes)
{
    int decoded = 0;
    for (uint8_t b : bytes) decoded += p.push(b);
    return decoded;
}

int main()
{
    assert(LD2450Parser::Decode(0x8000 | 300) == 300);
    assert(LD2450Parser::Decode(300) == -300);
    assert(LD2450Parser::Decode(0) == 0);

    // Example from the datasheet: x = -782 mm, y = 1713 mm, speed = -16 cm/s.
    const std::vector<uint8_t> example = {
        0xAA, 0xFF, 0x03, 0x00,
        0x0E, 0x03, 0xB1, 0x86, 0x10, 0x00, 0x40, 0x01,
        0, 0, 0, 0, 0, 0, 0, 0,
        0, 0, 0, 0, 0, 0, 0, 0,
        0x55, 0xCC};
    LD2450Parser p;
    assert(feed(p, example) == 1);
    assert(p.targets[0].valid);
    assert(p.targets[0].x == -782 && p.targets[0].y == 1713 && p.targets[0].speed == -16);
    assert(p.targets[0].resolution == 320);
    assert(p.targets[0].distance() == 1883);
    assert(p.targets[0].angle() == -25);
    assert(!p.targets[1].valid && !p.targets[2].valid);

    const int three[3][4] = {{100, 1000, 0, 360}, {-500, 2500, 12, 360}, {0, 0, 0, 0}};
    assert(feed(p, frame(three)) == 1);
    assert(p.targets[0].valid && p.targets[0].x == 100 && p.targets[0].speed == 0);
    assert(p.targets[1].valid && p.targets[1].x == -500 && p.targets[1].speed == 12);
    assert(!p.targets[2].valid);
    assert(p.frames == 2 && p.errors == 0);

    // Garbage and partial headers before a frame resynchronize.
    std::vector<uint8_t> noisy = {0x00, 0xAA, 0x12, 0xAA, 0xAA, 0xFF, 0x03};
    std::vector<uint8_t> f = frame(three);
    noisy.insert(noisy.end(), f.begin(), f.end());
    assert(feed(p, noisy) == 1);
    assert(p.frames == 3);

    // A frame with a broken footer is rejected and does not change targets.
    const int other[3][4] = {{-1, 7000, -5, 360}, {0, 0, 0, 0}, {0, 0, 0, 0}};
    std::vector<uint8_t> broken = frame(other);
    broken[29] = 0x00;
    const uint32_t errors = p.errors;
    assert(feed(p, broken) == 0);
    assert(p.errors == errors + 1 && p.targets[0].x == 100);
    assert(feed(p, frame(other)) == 1);
    assert(p.targets[0].x == -1 && p.targets[0].y == 7000 && !p.targets[1].valid);

    // Frames split across arbitrary reads.
    const std::vector<uint8_t> a = frame(three);
    for (size_t i = 0; i + 1 < a.size(); ++i) assert(!p.push(a[i]));
    assert(p.push(a.back()));
    return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp) / 'ld2450.cpp'
    exe = Path(tmp) / 'ld2450'
    cpp.write_text(program)
    subprocess.run(['c++', '-std=c++11', '-Wall', '-Wextra', '-Werror',
                    '-I' + str(root / 'include'), str(cpp), '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
print('LD2450 decoder tests passed')
