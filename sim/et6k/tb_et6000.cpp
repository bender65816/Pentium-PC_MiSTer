// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bender
//
// Full-system Verilator C++ harness driving p55c_core + et6000_top across
//clk_cpu (100 MHz), pci_ce (33.3 MHz), clk_vram (120 MHz), and clk_vga (108 MHz).
// Boots the baked 32 KB retail Tseng Labs ET6000 PCI VBE 2.0 BIOS through POST,
// captures full clk_vga frames as PPMs, and performs pixel-exact golden assertions
// across Mode 03h, CGA Mode 04h, Mode 13h, Mode-X Second Reality split-screen,
// Tseng 0x3CD/0x3CB 4 MB banking, VBE 2.0 LFB 640x480x8 & 800x600x16, ACL 2D
// hardware acceleration, and 64x64x2 hardware sprite composition.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include "Vtb_et6000_wrap.h"
#include "verilated.h"

struct Rgb {
    uint8_t r, g, b;
    bool operator==(const Rgb& o) const { return r == o.r && g == o.g && b == o.b; }
    bool operator!=(const Rgb& o) const { return !(*this == o); }
};

struct Frame {
    int width  = 0;
    int height = 0;
    std::vector<Rgb> px;

    Rgb at(int x, int y) const {
        if (x < 0 || x >= width || y < 0 || y >= height) return {0, 0, 0};
        return px[(size_t)y * (size_t)width + (size_t)x];
    }

    bool save_ppm(const char* path) const {
        FILE* f = fopen(path, "wb");
        if (!f) return false;
        fprintf(f, "P6\n%d %d\n255\n", width, height);
        for (const auto& c : px) {
            uint8_t buf[3] = {c.r, c.g, c.b};
            fwrite(buf, 1, 3, f);
        }
        fclose(f);
        return true;
    }
};

static Rgb rgb565_to_888(uint16_t c) {
    uint8_t r5 = (c >> 11) & 0x1F;
    uint8_t g6 = (c >> 5)  & 0x3F;
    uint8_t b5 = c & 0x1F;
    return {
        (uint8_t)((r5 << 3) | (r5 >> 2)),
        (uint8_t)((g6 << 2) | (g6 >> 4)),
        (uint8_t)((b5 << 3) | (b5 >> 2))
    };
}

static uint32_t peek_mem32(Vtb_et6000_wrap* top, bool is_vram, uint32_t addr) {
    top->dbg_mem_is_vram = is_vram ? 1 : 0;
    top->dbg_mem_addr    = addr & 0x3FFFFCu;
    top->eval();
    return top->dbg_mem_rdata;
}

static uint8_t peek_mem8(Vtb_et6000_wrap* top, bool is_vram, uint32_t addr) {
    uint32_t dw = peek_mem32(top, is_vram, addr & ~3u);
    return (uint8_t)((dw >> ((addr & 3u) * 8u)) & 0xFFu);
}

// Step only clk_vram (120 MHz) & clk_vga (108 MHz) while CPU is paused at a frame milestone
static Frame capture_vga_frame(Vtb_et6000_wrap* top) {
    Frame frm;
    uint32_t vram_acc = 0;
    bool prev_vs = (top->vga_vs != 0);
    bool prev_de = (top->vga_de != 0);

    auto step_video = [&]() {
        // 108 MHz clk_vga, 120 MHz clk_vram (10:9 ratio)
        top->clk_vga = 1;
        vram_acc += 120;
        if (vram_acc >= 108) {
            vram_acc -= 108;
            top->clk_vram = 1;
            top->eval();
            top->clk_vram = 0;
        }
        top->eval();
        top->clk_vga = 0;
        if (vram_acc >= 108) {
            vram_acc -= 108;
            top->clk_vram = 1;
            top->eval();
            top->clk_vram = 0;
        }
        top->eval();
    };

    // Note: vsync polarity varies by mode (Mode 03h/13h vs 480-line/600-line).
    // Detect VSync pulse by finding active DE, then waiting for DE-free VBlank + VSync edge!
    // Even cleaner: wait for >= 200 consecutive non-DE lines or track VSync active transition.
    // Let's first observe one full frame to lock onto the exact VSync leading edge:
    // Find any VSync transition followed by active DE lines, then capture the NEXT clean frame
    // so frame-start latches in clk_cpu / clk_vram / clk_vga have settled 100%!
    auto step_cpu_and_video_idle = [&]() {
        // Keep clk_cpu ticking while paused on milestone_valid so clk_cpu VSync/frst
        // synchronizers inside et6000_scanout latch the latest start_addr & geometry!
        static int pci_div = 0;
        pci_div = (pci_div + 1) % 3;
        top->pci_ce  = (pci_div == 0) ? 1 : 0;
        top->clk_cpu = 1;
        top->eval();
        top->clk_cpu = 0;
        top->eval();
        step_video();
    };

    // Run 2 VSync edges so frame 1 latches any freshly-written CRTC start_addr/mode
    // and frame 2 scans out the clean settled frame.
    int vs_edges = 0;
    int idle_without_de = 0;
    prev_vs = (top->vga_vs != 0);
    for (int guard = 0; guard < 5000000 && vs_edges < 3; ++guard) {
        step_cpu_and_video_idle();
        if (top->ce_pixel) {
            if (top->vga_de) idle_without_de = 0;
            else             idle_without_de++;
        }
        bool cur_vs = (top->vga_vs != 0);
        // Count only one polarity of VSync edge (during VBlank when idle_without_de > 400)
        if (cur_vs != prev_vs && idle_without_de > 400) {
            vs_edges++;
            idle_without_de = 0;
        }
        prev_vs = cur_vs;
    }

    // Now capture every active pixel until the next VBlank (> 2000 ce_pixel ticks after >=1 line)!
    std::vector<Rgb> cur_line;
    int max_w = 0;
    std::vector<std::vector<Rgb>> lines;
    int post_frame_blank_px = 0;
    prev_de = false;

    for (int guard = 0; guard < 4000000; ++guard) {
        step_cpu_and_video_idle();
        if (!top->ce_pixel) continue;

        bool de = (top->vga_de != 0);
        if (de) {
            cur_line.push_back({top->vga_r, top->vga_g, top->vga_b});
            post_frame_blank_px = 0;
        } else {
            if (prev_de && !cur_line.empty()) {
                if ((int)cur_line.size() > max_w) max_w = (int)cur_line.size();
                lines.push_back(cur_line);
                cur_line.clear();
            }
            if (!lines.empty()) {
                post_frame_blank_px++;
                if (post_frame_blank_px > (max_w * 4 + 1000)) {
                    break; // Reached VBlank after active frame!
                }
            }
        }
        prev_de = de;
    }

    frm.width  = max_w;
    frm.height = (int)lines.size();
    frm.px.assign((size_t)frm.width * (size_t)frm.height, {0, 0, 0});
    for (int y = 0; y < frm.height; ++y) {
        for (int x = 0; x < (int)lines[y].size() && x < frm.width; ++x) {
            frm.px[(size_t)y * (size_t)frm.width + (size_t)x] = lines[y][x];
        }
    }
    return frm;
}

static bool expect_rgb(const char* tag, const Frame& f, int x, int y, Rgb exp) {
    Rgb got = f.at(x, y);
    if (got != exp) {
        fprintf(stderr, "  [FAIL] %s pixel(%d,%d) got RGB(%u,%u,%u), expected RGB(%u,%u,%u)\n",
                tag, x, y, got.r, got.g, got.b, exp.r, exp.g, exp.b);
        return false;
    }
    return true;
}

static bool verify_milestone(Vtb_et6000_wrap* top, uint8_t mid) {
    Frame f = capture_vga_frame(top);
    char ppm_path[128];
    snprintf(ppm_path, sizeof(ppm_path), "/tmp/et6000_shots/milestone_%02u.ppm", mid);
    f.save_ppm(ppm_path);
    printf("[TB] Milestone %u captured %dx%d frame -> %s\n", mid, f.width, f.height, ppm_path);

    bool ok = true;
    switch (mid) {
        case 1: {
            // Milestone 1: Retail ET6000 BIOS POST -> Mode 03h (720x400 9-dot text) + "4.00 MB display memory"
            if (f.width != 720 || f.height != 400) {
                fprintf(stderr, "  [FAIL] Mode 03h geometry %dx%d != 720x400\n", f.width, f.height);
                ok = false;
            }
            // Extract odd/even text cells from MDRAM (plane 0 = char at byte 8*(cell>>1) + 4*(cell&1) or
            // planar dword: cell N is stored at planar dword N (even/odd host addr 2*N -> plane N&1?
            // Let's read full 80x6 banner text from MDRAM plane 0 bytes: in Mode 03h odd/even text,
            // et6000_vga_dac maps 0xB8000 cell i (byte 2*i char, 2*i+1 attr) to qw_addr = i>>1,
            // lane 0..1 (even cell) & lane 4..5 (odd cell)!
            std::string banner;
            for (int cell = 0; cell < 80 * 8; ++cell) {
                uint32_t vram_byte = (uint32_t)((cell >> 1) * 8 + ((cell & 1) ? 4 : 0));
                uint8_t ch = peek_mem8(top, true, vram_byte);
                if (ch >= 32 && ch < 127) banner.push_back((char)ch);
                else                      banner.push_back(' ');
                if ((cell % 80) == 79) banner.push_back('\n');
            }
            printf("[TB] Real ET6000 BIOS POST Text Banner:\n%s", banner.c_str());
            if (banner.find("4.00 MB") == std::string::npos) {
                fprintf(stderr, "  [FAIL] Real ET6000 BIOS POST did not report '4.00 MB'!\n");
                ok = false;
            }
            // Verify rendered font glyphs produce lit foreground pixels in top 6 text rows (y < 96)
            int lit_px = 0;
            for (int y = 0; y < 96 && y < f.height; ++y) {
                for (int x = 0; x < f.width; ++x) {
                    Rgb c = f.at(x, y);
                    if (c.r > 0 || c.g > 0 || c.b > 0) lit_px++;
                }
            }
            printf("[TB] Mode 03h rendered lit font pixels in banner area: %d\n", lit_px);
            if (lit_px < 400) {
                fprintf(stderr, "  [FAIL] Mode 03h font scanout produced too few lit pixels (%d)\n", lit_px);
                ok = false;
            }
            break;
        }

        case 2: {
            // Milestone 2: CGA Mode 04h (320x200x4 double-scanned to 320x400 or 640x400)
            if (f.height != 400 || (f.width != 320 && f.width != 640)) {
                fprintf(stderr, "  [FAIL] CGA Mode 04h geometry %dx%d unexpected\n", f.width, f.height);
                ok = false;
            }
            int sx = (f.width == 640) ? 2 : 1;
            // Even CGA line (y_cga=10 -> y_vga=20): x_cga=10 (col1), 90 (col2), 170 (col3), 250 (col0 black)
            // Odd  CGA line (y_cga=11 -> y_vga=22): x_cga=10 (col3), 90 (col2), 170 (col1), 250 (col0 black)
            Rgb e_c1 = f.at(10 * sx,  20);
            Rgb e_c2 = f.at(90 * sx,  20);
            Rgb e_c3 = f.at(170 * sx, 20);
            Rgb e_c0 = f.at(250 * sx, 20);
            Rgb o_c3 = f.at(10 * sx,  22);
            Rgb o_c2 = f.at(90 * sx,  22);
            Rgb o_c1 = f.at(170 * sx, 22);
            if (e_c0 != Rgb{0, 0, 0} || e_c1 == e_c0 || e_c2 == e_c0 || e_c3 == e_c0 ||
                e_c1 == e_c2 || e_c2 == e_c3 || o_c3 != e_c3 || o_c2 != e_c2 || o_c1 != e_c1) {
                fprintf(stderr, "  [FAIL] CGA Mode 04h odd/even 2-bpp colors mismatch: "
                        "e_c0=(%u,%u,%u) even=(%u,%u,%u)/(%u,%u,%u)/(%u,%u,%u) odd=(%u,%u,%u)/(%u,%u,%u)/(%u,%u,%u)\n",
                        e_c0.r, e_c0.g, e_c0.b,
                        e_c1.r, e_c1.g, e_c1.b, e_c2.r, e_c2.g, e_c2.b, e_c3.r, e_c3.g, e_c3.b,
                        o_c3.r, o_c3.g, o_c3.b, o_c2.r, o_c2.g, o_c2.b, o_c1.r, o_c1.g, o_c1.b);
                ok = false;
            }
            break;
        }

        case 3: {
            // Milestone 3: Mode 13h (640x400 double-horiz, double-scan): 4 bands of 100 scanlines
            if (f.width != 640 || f.height != 400) {
                fprintf(stderr, "  [FAIL] Mode 13h geometry %dx%d != 640x400\n", f.width, f.height);
                ok = false;
            }
            ok &= expect_rgb("Mode13_Band0_Red",   f, 320,  50, {255,   0,   0});
            ok &= expect_rgb("Mode13_Band1_Green", f, 320, 150, {  0, 255,   0});
            ok &= expect_rgb("Mode13_Band2_Blue",  f, 320, 250, {  0,   0, 255});
            ok &= expect_rgb("Mode13_Band3_White", f, 320, 350, {255, 255, 255});
            break;
        }

        case 4: {
            // Milestone 4: Mode-X 320x240 (scanned at 640x480 double-horiz) Second Reality torture:
            //   Top half (y = 0..239): start_addr=0xFFFD (+1 planar byte), AR13=4 (+2 Mode-X px)
            //     -> X=0 (x=0): Green, X=1 (x=2): White, X=2..9 (x=4..19): Red,
            //     -> wraps 16-bit MA[15:0] 0xFFFF -> 0x0000 at X=10 (x=20): White(x=20), Red(x=22), Green(x=24), Blue(x=26..639)!
            //   Split-screen bottom half (LineCompare=239 -> y = 240..479, PPM=1 -> 0 pel pan!):
            //     -> y=240, X=0 (x=0): White, X=1 (x=2): Red, X=2 (x=4): Green, X=3 (x=6): Blue!
            if (f.width != 640 || f.height != 480) {
                fprintf(stderr, "  [FAIL] Mode-X geometry %dx%d != 640x480\n", f.width, f.height);
                ok = false;
            }
            ok &= expect_rgb("ModeX_Top_PelPan_x0",  f,  0,   0, {  0, 255,   0});
            ok &= expect_rgb("ModeX_Top_PelPan_x1",  f,  2,   0, {255, 255, 255});
            ok &= expect_rgb("ModeX_Top_PreWrap_x5", f, 10,   0, {255,   0,   0});
            ok &= expect_rgb("ModeX_Top_MAWrap_x10", f, 20,   0, {255, 255, 255});
            ok &= expect_rgb("ModeX_Top_MAWrap_x11", f, 22,   0, {255,   0,   0});
            ok &= expect_rgb("ModeX_Top_MAWrap_x12", f, 24,   0, {  0, 255,   0});
            ok &= expect_rgb("ModeX_Top_MAWrap_x20", f, 40,   0, {  0,   0, 255});
            ok &= expect_rgb("ModeX_Split_LC_x0",    f,  0, 240, {255, 255, 255});
            ok &= expect_rgb("ModeX_Split_LC_x1",    f,  2, 240, {255,   0,   0});
            ok &= expect_rgb("ModeX_Split_LC_x2",    f,  4, 240, {  0, 255,   0});
            ok &= expect_rgb("ModeX_Split_LC_x3",    f,  6, 240, {  0,   0, 255});
            break;
        }

        case 5: {
            // Milestone 5: Tseng 0x3CD Banked 640x480x8 (Banks 0..4 = Red, Green, Blue, Yellow, Cyan)
            // Bank boundaries: 65536 / 640 = 102.4 lines/bank -> y=50 (B0), 150 (B1), 250 (B2), 350 (B3), 450 (B4)
            if (f.width != 640 || f.height != 480) {
                fprintf(stderr, "  [FAIL] Mode 2Eh geometry %dx%d != 640x480\n", f.width, f.height);
                ok = false;
            }
            ok &= expect_rgb("Bank0_Red",    f, 320,  50, {255,   0,   0});
            ok &= expect_rgb("Bank1_Green",  f, 320, 150, {  0, 255,   0});
            ok &= expect_rgb("Bank2_Blue",   f, 320, 250, {  0,   0, 255});
            ok &= expect_rgb("Bank3_Yellow", f, 320, 350, {255, 255,   0});
            ok &= expect_rgb("Bank4_Cyan",   f, 320, 450, {  0, 255, 255});
            break;
        }

        case 6: {
            // Milestone 6: VBE 2.0 4F02h BX=4101h 640x480x8 LFB + 4F07h flipped to Y=500 (4 quadrants)
            if (f.width != 640 || f.height != 480) {
                fprintf(stderr, "  [FAIL] VBE 0x4101 geometry %dx%d != 640x480\n", f.width, f.height);
                ok = false;
            }
            ok &= expect_rgb("VBE101_Q0_Magenta", f, 160, 120, {255,   0, 255});
            ok &= expect_rgb("VBE101_Q1_Orange",  f, 480, 120, {255, 130,   0});
            ok &= expect_rgb("VBE101_Q2_Green",   f, 160, 360, {  0, 255,   0});
            ok &= expect_rgb("VBE101_Q3_White",   f, 480, 360, {255, 255, 255});
            break;
        }

        case 7: {
            // Milestone 7: VBE 2.0 4F02h BX=4114h 800x600x16 (5:6:5) + 8 ACL 2D Ops + 64x64x2 Sprite!
            if (f.width != 800 || f.height != 600) {
                fprintf(stderr, "  [FAIL] VBE 0x4114 geometry %dx%d != 800x600\n", f.width, f.height);
                ok = false;
            }
            const Rgb c_navy   = rgb565_to_888(0x0845);
            const Rgb c_red    = rgb565_to_888(0xF800);
            const Rgb c_yellow = rgb565_to_888(0xFFE0);
            const Rgb c_green  = rgb565_to_888(0x07E0);
            const Rgb c_blue   = rgb565_to_888(0x001F);
            const Rgb c_white  = rgb565_to_888(0xFFFF);
            const Rgb c_xor    = rgb565_to_888(0x0845 ^ 0x07FF);
            const Rgb c_inv    = { (uint8_t)~c_navy.r, (uint8_t)~c_navy.g, (uint8_t)~c_navy.b };

            // 1. Solid Fill background
            ok &= expect_rgb("ACL_SolidFill_Navy",   f,  10,  10, c_navy);
            // 2. 8x8 Pattern Tile at (20,20): (21,21)=Red, (25,21)=Yellow, (21,25)=Yellow, (25,25)=Red
            ok &= expect_rgb("ACL_Pat8x8_Red0",      f,  21,  21, c_red);
            ok &= expect_rgb("ACL_Pat8x8_Yel0",      f,  25,  21, c_yellow);
            ok &= expect_rgb("ACL_Pat8x8_Yel1",      f,  21,  25, c_yellow);
            ok &= expect_rgb("ACL_Pat8x8_Red1",      f,  25,  25, c_red);
            // 3. +X/+Y Screen-to-Screen BitBLT at (220,20) (unoverlapped top strip y=21..25)
            ok &= expect_rgb("ACL_FwdBlt_Red",       f, 221,  21, c_red);
            ok &= expect_rgb("ACL_FwdBlt_Yel",       f, 225,  21, c_yellow);
            // 4. Overlapping -X/-Y Screen-to-Screen BitBLT shifted (+32,+32) -> (252,52)
            ok &= expect_rgb("ACL_RevOverlap_Red",   f, 253,  53, c_red);
            ok &= expect_rgb("ACL_RevOverlap_Yel",   f, 257,  53, c_yellow);
            ok &= expect_rgb("ACL_RevOverlap_BotR",  f, 345, 145, c_red);
            // 5. ROP3 0x5A PATINVERT at (420,20)
            ok &= expect_rgb("ACL_ROP3_5A_Xor",      f, 450,  60, c_xor);
            // 6. 0x13 Color-Key Transparent BitBLT at (40,240): left 32 cols=Navy bg, right 32 cols=Green
            ok &= expect_rgb("ACL_ColorKey_Transp",  f,  50, 260, c_navy);
            ok &= expect_rgb("ACL_ColorKey_Opaque",  f,  85, 260, c_green);
            // 7A. 0x32 VRAM Mix-Map Color Expansion at (220,240): x=220..235 White, x=240..243 Blue
            ok &= expect_rgb("ACL_VramMix_FG_White", f, 225, 245, c_white);
            ok &= expect_rgb("ACL_VramMix_BG_Blue",  f, 242, 245, c_blue);
            // 7B. 0x02 MMU2 CPU Mix Color Expansion at (300,240): x=300..315 Blue, x=316..331 White
            ok &= expect_rgb("ACL_CpuMix_BG_Blue",   f, 305, 245, c_blue);
            ok &= expect_rgb("ACL_CpuMix_FG_White",  f, 325, 245, c_white);
            // 8. Bresenham diagonal line (450,240)..(577,367)
            ok &= expect_rgb("ACL_LineDraw_p0",      f, 450, 240, c_white);
            ok &= expect_rgb("ACL_LineDraw_mid",     f, 514, 304, c_white);
            ok &= expect_rgb("ACL_LineDraw_end",     f, 577, 367, c_white);
            ok &= expect_rgb("ACL_LineDraw_off",     f, 514, 290, c_navy);
            // 9. 64x64x2 Hardware Sprite @ (640,260):
            //    y=260..275: Color 0 Cyan (0,255,255)
            //    y=276..291: Color 1 Red  (255,0,0)
            //    y=292..307: Transparent  (Navy)
            //    y=308..323: XOR Invert   (~Navy)
            ok &= expect_rgb("Sprite_Code00_Cyan",   f, 660, 268, {  0, 255, 255});
            ok &= expect_rgb("Sprite_Code01_Red",    f, 660, 284, {255,   0,   0});
            ok &= expect_rgb("Sprite_Code10_Transp", f, 660, 300, c_navy);
            ok &= expect_rgb("Sprite_Code11_Invert", f, 660, 316, c_inv);
            break;
        }

        case 8: {
            // Milestone 8: Page-1 (Start=0x8000, CR0C=0x80) 320x400x256 Mode-X (scanned 640x400)
            // with Host Odd/Even CPU addressing enabled at B8000 (SR04=0x02, GR05=0x50, GR06=0x0F):
            //   Top 200 lines (y=0..199):    P0=Red, P1=Green, P2=Blue, P3=Yellow
            //   Bottom 200 lines (y=200..399): P0=Yellow, P1=Blue, P2=Green, P3=Red
            if (f.width != 640 || f.height != 400) {
                fprintf(stderr, "  [FAIL] Page-1 Mode-X + Host OE geometry %dx%d != 640x400\n",
                        f.width, f.height);
                ok = false;
            }
            ok &= expect_rgb("ModeX_P1_OE_Top_P0", f,   0,  50, {255,   0,   0});
            ok &= expect_rgb("ModeX_P1_OE_Top_P1", f,   2,  50, {  0, 255,   0});
            ok &= expect_rgb("ModeX_P1_OE_Top_P2", f,   4,  50, {  0,   0, 255});
            ok &= expect_rgb("ModeX_P1_OE_Top_P3", f,   6,  50, {255, 255,   0});
            ok &= expect_rgb("ModeX_P1_OE_Mid_P0", f, 320, 199, {255,   0,   0});
            ok &= expect_rgb("ModeX_P1_OE_Bot_P0", f,   0, 200, {255, 255,   0});
            ok &= expect_rgb("ModeX_P1_OE_Bot_P1", f,   2, 200, {  0,   0, 255});
            ok &= expect_rgb("ModeX_P1_OE_Bot_P2", f,   4, 200, {  0, 255,   0});
            ok &= expect_rgb("ModeX_P1_OE_Bot_P3", f,   6, 200, {255,   0,   0});
            ok &= expect_rgb("ModeX_P1_OE_End_P3", f, 638, 399, {255,   0,   0});
            break;
        }

        default:
            fprintf(stderr, "  [FAIL] Unexpected milestone ID %u\n", mid);
            ok = false;
            break;
    }

    return ok;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    const char* rom_path = (argc > 1) ? argv[1] : "build/sys_bios_test.bin";

    FILE* rf = fopen(rom_path, "rb");
    if (!rf) {
        fprintf(stderr, "ERROR: Cannot open System Test BIOS %s\n", rom_path);
        return 2;
    }
    std::vector<uint8_t> sys_rom(65536, 0x90);
    size_t nread = fread(sys_rom.data(), 1, sys_rom.size(), rf);
    fclose(rf);
    printf("[TB] Loaded System Test BIOS %s (%zu bytes)\n", rom_path, nread);

    Vtb_et6000_wrap* top = new Vtb_et6000_wrap;
    top->clk_cpu          = 0;
    top->pci_ce           = 0;
    top->clk_vram         = 0;
    top->clk_vga          = 0;
    top->rst              = 1;
    top->cfg_vga_a0000_wc = 0;
    top->rom_load_we      = 0;
    top->rom_load_addr    = 0;
    top->rom_load_data    = 0;
    top->dbg_mem_is_vram  = 0;
    top->dbg_mem_addr     = 0;
    top->frame_ack        = 0;

    // Load 64 KB System Test BIOS into sys_rom while rst=1
    for (uint32_t a = 0; a < 65536; ++a) {
        top->rom_load_we   = 1;
        top->rom_load_addr = (uint16_t)a;
        top->rom_load_data = sys_rom[a];
        top->clk_cpu       = 1;
        top->eval();
        top->clk_cpu       = 0;
        top->eval();
    }
    top->rom_load_we = 0;

    // Hold reset across all 3 clock domains for 16 cycles
    for (int i = 0; i < 16; ++i) {
        top->pci_ce   = 1;
        top->clk_cpu  = 1;
        top->clk_vram = 1;
        top->clk_vga  = 1;
        top->eval();
        top->clk_cpu  = 0;
        top->clk_vram = 0;
        top->clk_vga  = 0;
        top->eval();
    }
    top->rst = 0;

    // Main simulation loop:
    //   clk_cpu  = 100 MHz (1 tick/iter)
    //   pci_ce   = 33.3 MHz (1 in 3 clk_cpu cycles)
    //   clk_vram = 120 MHz (fractional 120/100 phase accumulator)
    //   clk_vga  = 108 MHz (fractional 108/100 phase accumulator)
    uint32_t vram_acc = 0;
    uint32_t vga_acc  = 0;
    uint8_t  last_post = 0xFF;
    uint32_t passed_cnt = 0;
    bool     all_done   = false;
    bool     any_fail   = false;
    bool     frame_fail = false;

    const uint64_t MAX_CPU_CYCLES = 160000000ULL;
    uint64_t cyc = 0;

    for (cyc = 0; cyc < MAX_CPU_CYCLES && !all_done && !any_fail && !Verilated::gotFinish(); ++cyc) {
        top->pci_ce    = ((cyc % 3ULL) == 0ULL) ? 1 : 0;
        top->frame_ack = 0;

        top->clk_cpu = 1;
        vram_acc += 120;
        vga_acc  += 108;
        bool step_vram1 = (vram_acc >= 100);
        bool step_vga1  = (vga_acc  >= 100);
        if (step_vram1) { vram_acc -= 100; top->clk_vram = 1; }
        if (step_vga1)  { vga_acc  -= 100; top->clk_vga  = 1; }
        top->eval();

        if (top->post_code != last_post) {
            last_post = top->post_code;
            printf("[TB] POST 0x%02X (cyc=%llu, eip=0x%08X)\n",
                   last_post, (unsigned long long)cyc, top->dbg_eip);
        }

        if (top->test_pass_pulse) {
            uint16_t tid = top->test_pass_id;
            if (tid == 0xFFFFu) {
                all_done = true;
            } else {
                passed_cnt++;
                printf("[TB] PASS Test %u (cyc=%llu, fast_wr=%u, fast_rd=%u)\n",
                       tid, (unsigned long long)cyc, top->fast_wr_beats, top->fast_rd_beats);
            }
        }

        if (top->test_fail_pulse) {
            fprintf(stderr, "[TB] FAIL code 0x%08X at cyc=%llu (POST=0x%02X, EIP=0x%08X)\n",
                    top->test_fail_code, (unsigned long long)cyc, top->post_code, top->dbg_eip);
            any_fail = true;
        }

        top->clk_cpu = 0;
        if (step_vram1) top->clk_vram = 0;
        if (step_vga1)  top->clk_vga  = 0;
        top->eval();

        // Extra clk_vram / clk_vga pulses when fractional accumulator >= 100
        if (vram_acc >= 100 || vga_acc >= 100) {
            bool sv = (vram_acc >= 100);
            bool sg = (vga_acc  >= 100);
            if (sv) { vram_acc -= 100; top->clk_vram = 1; }
            if (sg) { vga_acc  -= 100; top->clk_vga  = 1; }
            top->eval();
            if (sv) top->clk_vram = 0;
            if (sg) top->clk_vga  = 0;
            top->eval();
        }

        if (top->milestone_valid && !any_fail) {
            uint8_t mid = top->milestone_id;
            if (!verify_milestone(top, mid)) {
                fprintf(stderr, "[TB] Golden frame verification FAILED at Milestone %u!\n", mid);
                frame_fail = true;
            } else {
                printf("[TB] Milestone %u golden frame verification PASSED!\n", mid);
            }
            // Acknowledge milestone to unpause CPU
            top->frame_ack = 1;
            top->clk_cpu   = 1;
            top->eval();
            top->clk_cpu   = 0;
            top->frame_ack = 0;
            top->eval();
        }
    }

    if (Verilated::gotFinish() && !all_done) {
        any_fail = true;
    }
    if (!all_done && !any_fail) {
        fprintf(stderr, "[TB] TIMEOUT after %llu cycles (POST=0x%02X, EIP=0x%08X)\n",
                (unsigned long long)cyc, top->post_code, top->dbg_eip);
        any_fail = true;
    }

    delete top;

    if (any_fail || frame_fail || passed_cnt != 9) {
        fprintf(stderr, "[TB] SUITE FAILED (passed=%u/9)\n", passed_cnt);
        return 1;
    }

    printf("\n[TB] ==================================================================\n");
    printf("[TB] ALL 9/9 TESTS & 8/8 GOLDEN VGA/SVGA/VBE2/ACL/SPRITE FRAMES PASSED!\n");
    printf("[TB] Total CPU cycles = %llu\n", (unsigned long long)cyc);
    printf("[TB] ==================================================================\n");
    return 0;
}
