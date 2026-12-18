#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <string>
#include <sys/stat.h>
#include <vector>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "lvgl.h"

#include "apt_splash.hpp"
#include "emu_hal.hpp"

extern "C" {
#include "nofrendo.h"
#include "nes/state.h"
}

namespace {

constexpr const char *kTag         = "AptNES";
constexpr const char *kRomDir      = "/sdcard/roms/nes";
constexpr const char *kSaveDir     = "/sdcard/saves/nes";
constexpr const char *kFdsBiosPath = "/sdcard/roms/nes/disksys.rom";

constexpr uint32_t kAudioRate      = 32000;
constexpr size_t   kAudioBufBytes  = 16384;

// Geometria Retrato 1,25x (256x224 -> 320x280) - coordenadas pares (CO5300)
constexpr int kSrcW         = 256;
constexpr int kSrcCropY     = 8;
constexpr int kSrcH         = 224;
constexpr int kDstW         = 320;
constexpr int kDstH         = 280;
constexpr int kSliceSrcH    = 16;
constexpr int kSliceDstH    = 20;
constexpr int kSliceCount   = kSrcH / kSliceSrcH; // 14 fatias
constexpr int kVideoX       = 44;
constexpr int kVideoY       = 44;

// Geometria Paisagem 1,75x (256x224 -> 448x392, 90° anti-horario, botoes no topo)
// Reaproveita s_dma_buf[2] (392 * 14 = 5488 px <= 320 * 20 = 6400 px)
constexpr int kLandW        = 448; // 256 * 7 / 4 (ao longo de py fisico)
constexpr int kLandH        = 392; // 224 * 7 / 4 (ao longo de px fisico)
constexpr int kLandPxStart  = 8;   // 8..400 (par)
constexpr int kLandPyStart  = 26;  // 26..474 (par)
constexpr int kLandSlicePy  = 14;  // 2 grupos de 7 linhas fisicas (par)
constexpr int kLandSlices   = kLandW / kLandSlicePy; // 32 fatias

static constexpr uint8_t kMap7to4[7] = {0, 0, 1, 2, 2, 3, 3};

static constexpr const char *kPaletteNames[NES_PALETTE_COUNT] = {
    "Nofrendo", "Composite", "NES Classic", "NTSC", "PVM", "Smooth"
};

struct RomEntry {
    std::string filename;
    std::string display_name;
    std::string full_path;
};

// Buffers de video e paleta em SRAM interna
DRAM_ATTR uint16_t s_pal_be[256] = {};
uint8_t           *s_nes_vidbuf  = nullptr;
uint16_t          *s_dma_buf[2]  = {nullptr, nullptr};
int                s_dma_idx     = 0;

// Estado do emulador
nes_t                    *s_nes            = nullptr;
std::vector<RomEntry>     s_roms;
std::string               s_cur_rom_base;
int                       s_cur_palette    = NES_PALETTE_PVM;
int                       s_volume_pct     = 75;

std::atomic<bool>         s_running{false};
std::atomic<bool>         s_paused{false};
std::atomic<bool>         s_landscape{false};
std::atomic<bool>         s_exit_game{false};
std::atomic<bool>         s_exit_factory{false};
std::atomic<bool>         s_menu_req{false};
std::atomic<bool>         s_resume_req{false};
std::atomic<bool>         s_reset_req{false};
std::atomic<int>          s_launch_idx{-1};
std::atomic<uint8_t>      s_pad_state{0};
std::atomic<bool>         s_emu_is_paused{false};
std::atomic<bool>         s_clear_screen_req{false};
// std::atomic<uint32_t>     s_dbg_frames{0};
// std::atomic<int>          s_dbg_stage{0};
// std::atomic<int>          s_dbg_slice{0};


TaskHandle_t              s_emu_task       = nullptr;
TaskHandle_t              s_audio_task     = nullptr;
TaskHandle_t              s_input_task     = nullptr;
StreamBufferHandle_t      s_audio_sb       = nullptr;

// Objetos LVGL
lv_obj_t *s_scr_menu       = nullptr;
lv_obj_t *s_scr_play       = nullptr;
lv_obj_t *s_pause_ov       = nullptr;
lv_obj_t *s_lbl_menu_sub   = nullptr;
lv_obj_t *s_lbl_menu_ctrl  = nullptr;
lv_obj_t *s_lbl_menu_pair  = nullptr;
lv_obj_t *s_lbl_vol        = nullptr;
lv_obj_t *s_lbl_pal        = nullptr;
lv_obj_t *s_lbl_pause_ctrl = nullptr;
lv_obj_t *s_lbl_status     = nullptr;

// ============================================================
// UTILITARIOS DE ARQUIVOS E PALETA
// ============================================================
void ensure_dir(const char *path)
{
    struct stat st = {};
    if (stat(path, &st) != 0) mkdir(path, 0777);
}

bool has_nes_ext(const std::string &name)
{
    if (name.size() < 4) return false;
    std::string ext = name.substr(name.size() - 4);
    for (char &c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext == ".nes";
}

std::string strip_ext(const std::string &name)
{
    size_t pos = name.find_last_of('.');
    return (pos == std::string::npos) ? name : name.substr(0, pos);
}

std::string make_save_path(const char *ext)
{
    return std::string(kSaveDir) + "/" + s_cur_rom_base + ext;
}

void scan_roms(void)
{
    s_roms.clear();
    if (!emu_hal::sd_is_mounted()) return;

    ensure_dir("/sdcard/roms");
    ensure_dir(kRomDir);
    ensure_dir("/sdcard/saves");
    ensure_dir(kSaveDir);

    DIR *dir = opendir(kRomDir);
    if (!dir) return;

    struct dirent *ent = nullptr;
    while ((ent = readdir(dir)) != nullptr) {
        if (ent->d_name[0] == '.') continue;
        std::string fname = ent->d_name;
        if (!has_nes_ext(fname)) continue;
        RomEntry r;
        r.filename     = fname;
        r.display_name = strip_ext(fname);
        r.full_path    = std::string(kRomDir) + "/" + fname;
        s_roms.push_back(std::move(r));
    }
    closedir(dir);

    std::sort(s_roms.begin(), s_roms.end(), [](const RomEntry &a, const RomEntry &b) {
        return a.display_name < b.display_name;
    });
    ESP_LOGI(kTag, "Encontradas %u ROMs em %s", (unsigned)s_roms.size(), kRomDir);
}

void build_nes_palette(int pal_idx)
{
    if (pal_idx < 0 || pal_idx >= NES_PALETTE_COUNT) pal_idx = NES_PALETTE_PVM;
    s_cur_palette = pal_idx;

    uint16_t *pal = static_cast<uint16_t *>(nofrendo_buildpalette(static_cast<nespal_t>(pal_idx), 16));
    if (!pal) return;
    for (int i = 0; i < 256; i++) {
        uint16_t c = pal[i];
        s_pal_be[i] = static_cast<uint16_t>((c >> 8) | (c << 8));
    }
    free(pal);
}

void save_battery_sram_if_present(void)
{
    if (s_nes && s_nes->cart && s_nes->cart->battery && !s_cur_rom_base.empty()) {
        std::string path = make_save_path(".sav");
        rom_savesram(path.c_str());
    }
}

void update_menu_ctrl_labels(void)
{
    bool en   = emu_hal::ext_pad_is_enabled();
    bool conn = emu_hal::ext_pad_is_connected();
    bool pair = emu_hal::ext_pad_is_pairing();

    if (s_lbl_menu_sub) {
        const char *cst = pair ? "Pareando..." : (conn ? "Ctrl OK" : (en ? "Aguard. Ctrl" : "Touch"));
        lv_label_set_text_fmt(s_lbl_menu_sub, "%s  |  Bat: %u%%",
                              cst, (unsigned)emu_hal::get_battery_percent());
    }
    if (s_lbl_menu_ctrl) {
        lv_label_set_text(s_lbl_menu_ctrl, en ? "Ctrl Ext: ON" : "Ctrl Ext: OFF");
    }
    if (s_lbl_menu_pair) {
        lv_label_set_text(s_lbl_menu_pair, pair ? "Pareando..." : "Parear");
    }
}

// ============================================================
// PIPELINE DE VIDEO: RETRATO 1,25x (320x280) E PAISAGEM 1,75x (448x392)
// ============================================================
inline void IRAM_ATTR expand_line_4to5(const uint8_t *src, uint16_t *dst)
{
    const uint16_t *pal = s_pal_be;
    for (int i = 0; i < kSrcW; i += 4) {
        uint16_t p0 = pal[src[i + 0]];
        uint16_t p1 = pal[src[i + 1]];
        uint16_t p2 = pal[src[i + 2]];
        uint16_t p3 = pal[src[i + 3]];
        dst[0] = p0;
        dst[1] = p1;
        dst[2] = p1;
        dst[3] = p2;
        dst[4] = p3;
        dst += 5;
    }
}

void nes_blit_portrait(uint8_t *bmp)
{
    // s_dbg_stage.store(2, std::memory_order_relaxed);
    for (int slice = 0; slice < kSliceCount; slice++) {
        // s_dbg_slice.store(slice, std::memory_order_relaxed);

        uint16_t *out = s_dma_buf[s_dma_idx];
        s_dma_idx ^= 1;

        int src_y_base = kSrcCropY + slice * kSliceSrcH;
        uint16_t *dst_row = out;

        for (int g = 0; g < 4; g++) {
            int sy = src_y_base + g * 4;
            const uint8_t *r0 = NES_SCREEN_GETPTR(bmp, 0, sy + 0);
            const uint8_t *r1 = NES_SCREEN_GETPTR(bmp, 0, sy + 1);
            const uint8_t *r2 = NES_SCREEN_GETPTR(bmp, 0, sy + 2);
            const uint8_t *r3 = NES_SCREEN_GETPTR(bmp, 0, sy + 3);

            expand_line_4to5(r0, dst_row);
            dst_row += kDstW;

            expand_line_4to5(r1, dst_row);
            memcpy(dst_row + kDstW, dst_row, kDstW * sizeof(uint16_t));
            dst_row += kDstW * 2;

            expand_line_4to5(r2, dst_row);
            dst_row += kDstW;

            expand_line_4to5(r3, dst_row);
            dst_row += kDstW;
        }

        int y0 = kVideoY + slice * kSliceDstH;
        emu_hal::display_draw_bitmap(kVideoX, y0, kVideoX + kDstW, y0 + kSliceDstH, out);
    }
}

void IRAM_ATTR nes_blit_landscape(uint8_t *bmp)
{
    const uint16_t *pal = s_pal_be;

    // 32 fatias ao longo de py fisico (cada fatia = 14 linhas fisicas x 392 colunas fisicas)
    // s_dbg_stage.store(3, std::memory_order_relaxed);
    for (int slice = 0; slice < kLandSlices; slice++) {
        // s_dbg_slice.store(slice, std::memory_order_relaxed);
        uint16_t *out = s_dma_buf[s_dma_idx];
        s_dma_idx ^= 1;

        int py_off  = slice * kLandSlicePy;
        int prev_sx = -1;
        uint16_t *dst_row = out;

        for (int r = 0; r < kLandSlicePy; r++) {
            // Rotacao 90° anti-horaria: lx = (kLandW - 1) - (py_off + r)
            int lx = (kLandW - 1) - (py_off + r);
            int sx = (lx / 7) * 4 + kMap7to4[lx % 7];

            if (sx == prev_sx && r > 0) {
                memcpy(dst_row, dst_row - kLandH, kLandH * sizeof(uint16_t));
            } else {
                const uint8_t *col = NES_SCREEN_GETPTR(bmp, sx, kSrcCropY);
                uint16_t *d = dst_row;
                for (int i = 0; i < kSrcH; i += 4) {
                    uint16_t p0 = pal[col[0]];
                    uint16_t p1 = pal[col[NES_SCREEN_PITCH]];
                    uint16_t p2 = pal[col[NES_SCREEN_PITCH * 2]];
                    uint16_t p3 = pal[col[NES_SCREEN_PITCH * 3]];
                    d[0] = p0;
                    d[1] = p0;
                    d[2] = p1;
                    d[3] = p2;
                    d[4] = p2;
                    d[5] = p3;
                    d[6] = p3;
                    d += 7;
                    col += NES_SCREEN_PITCH * 4;
                }
                prev_sx = sx;
            }
            dst_row += kLandH;
        }

        int py0 = kLandPyStart + py_off;
        emu_hal::display_draw_bitmap(kLandPxStart, py0,
                                     kLandPxStart + kLandH, py0 + kLandSlicePy, out);
    }
}

void nes_blit_frame(uint8_t *bmp)
{
    if (!bmp || !s_dma_buf[0] || !s_dma_buf[1]) return;
    if (s_landscape.load(std::memory_order_relaxed)) {
        nes_blit_landscape(bmp);
    } else {
        nes_blit_portrait(bmp);
    }
}

// ============================================================
// TASKS: AUDIO (CORE 0), INPUT TOUCH + ESP-NOW (CORE 0), EMU (CORE 1)
// ============================================================
void audio_task_fn(void *)
{
    int16_t chunk[512];
    while (s_running.load(std::memory_order_relaxed)) {
        if (s_paused.load(std::memory_order_relaxed)) {
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        size_t n = xStreamBufferReceive(s_audio_sb, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            emu_hal::audio_write(chunk, n, 40);
        }
    }
    s_audio_task = nullptr;
    vTaskDelete(nullptr);
}

void input_poll_task_fn(void *)
{
    EmuTouchPoint pts[5];
    bool prev_menu     = false;
    bool prev_ext_menu = false;

    while (s_running.load(std::memory_order_relaxed)) {
        if (emu_hal::poll_menu_hw_button()) {
            s_menu_req.store(true);
        }

        // Botoes do controle externo ESP-NOW (ativos mesmo em pausa para despausar no MENU)
        uint16_t ext = emu_hal::ext_pad_get_buttons();
        bool ext_menu = (ext & APT_BTN_MENU) != 0;
        if (ext_menu && !prev_ext_menu) {
            s_menu_req.store(true);
        }
        prev_ext_menu = ext_menu;

        if (s_paused.load(std::memory_order_relaxed)) {
            s_pad_state.store(0);
            prev_menu = false;
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        uint8_t mask = 0;
        if (ext & APT_BTN_UP)     mask |= NES_PAD_UP;
        if (ext & APT_BTN_DOWN)   mask |= NES_PAD_DOWN;
        if (ext & APT_BTN_LEFT)   mask |= NES_PAD_LEFT;
        if (ext & APT_BTN_RIGHT)  mask |= NES_PAD_RIGHT;
        if (ext & APT_BTN_A)      mask |= NES_PAD_A;
        if (ext & APT_BTN_B)      mask |= NES_PAD_B;
        if (ext & APT_BTN_START)  mask |= NES_PAD_START;
        if (ext & APT_BTN_SELECT) mask |= NES_PAD_SELECT;

        bool menu_hit = false;

        // No modo retrato, soma tambem os controles multi-touch na tela
        if (!s_landscape.load(std::memory_order_relaxed)) {
            uint8_t n = emu_hal::touch_read_multi(pts, 5);
            for (uint8_t i = 0; i < n; i++) {
                int tx = pts[i].x;
                int ty = pts[i].y;

                if (ty < 44) {
                    if (tx < 152)       mask |= NES_PAD_SELECT;
                    else if (tx <= 258) menu_hit = true;
                    else                mask |= NES_PAD_START;
                    continue;
                }

                if (ty >= 328) {
                    if (tx < 195) {
                        int dx = tx - 98;
                        int dy = ty - 418;
                        if (dx < -18)      mask |= NES_PAD_LEFT;
                        else if (dx > 18)  mask |= NES_PAD_RIGHT;
                        if (dy < -18)      mask |= NES_PAD_UP;
                        else if (dy > 18)  mask |= NES_PAD_DOWN;
                    } else {
                        int dbx = tx - 256, dby = ty - 444;
                        int dax = tx - 344, day = ty - 392;
                        bool hit_b = (dbx * dbx + dby * dby) <= (50 * 50);
                        bool hit_a = (dax * dax + day * day) <= (50 * 50);
                        if (hit_b) mask |= NES_PAD_B;
                        if (hit_a) mask |= NES_PAD_A;
                        if (!hit_b && !hit_a) {
                            if (tx >= 300) mask |= NES_PAD_A;
                            else           mask |= NES_PAD_B;
                        }
                    }
                }
            }
        }

        if (menu_hit && !prev_menu) {
            s_menu_req.store(true);
        }
        prev_menu = menu_hit;
        s_pad_state.store(mask, std::memory_order_relaxed);
        vTaskDelay(pdMS_TO_TICKS(8));
    }

    s_input_task = nullptr;
    vTaskDelete(nullptr);
}

void emu_task_fn(void *)
{
    int16_t audio_tmp[1400];
    int64_t next_frame_us = esp_timer_get_time();
    int skip_frames = 0;

    while (s_running.load(std::memory_order_relaxed)) {
        if (s_paused.load(std::memory_order_acquire)) {
            s_emu_is_paused.store(true, std::memory_order_release);
            // s_dbg_stage.store(0, std::memory_order_relaxed);
            next_frame_us = esp_timer_get_time();
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }
        s_emu_is_paused.store(false, std::memory_order_release);

        if (s_clear_screen_req.exchange(false, std::memory_order_acq_rel)) {
            emu_hal::display_clear_black();
        }

        int refresh = (s_nes && s_nes->refresh_rate > 0) ? s_nes->refresh_rate : 60;
        int64_t frame_us = 1000000LL / refresh;

        input_update(0, s_pad_state.load(std::memory_order_relaxed));
        bool draw = (skip_frames == 0);
        // s_dbg_stage.store(1, std::memory_order_relaxed);
        nes_emulate(draw);
        // s_dbg_frames.fetch_add(1, std::memory_order_relaxed);

        if (s_nes && s_nes->apu && s_nes->apu->buffer && s_audio_sb) {
            // s_dbg_stage.store(4, std::memory_order_relaxed);
            int frames = s_nes->apu->samples_per_frame;
            int total_samples = s_nes->apu->stereo ? (frames * 2) : frames;
            if (total_samples > 1400) total_samples = 1400;

            int vol = s_volume_pct;
            if (vol <= 0) {
                memset(audio_tmp, 0, static_cast<size_t>(total_samples) * sizeof(int16_t));
            } else {
                const short *src = s_nes->apu->buffer;
                for (int i = 0; i < total_samples; i++) {
                    audio_tmp[i] = static_cast<int16_t>((static_cast<int32_t>(src[i]) * vol) / 100);
                }
            }
            xStreamBufferSend(s_audio_sb, audio_tmp,
                              static_cast<size_t>(total_samples) * sizeof(int16_t),
                              pdMS_TO_TICKS(18));
        }

        // s_dbg_stage.store(5, std::memory_order_relaxed);
        next_frame_us += frame_us;
        int64_t now_us = esp_timer_get_time();
        int64_t rem_us = next_frame_us - now_us;

        if (rem_us > 1500) {
            vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(rem_us / 1000)));
            skip_frames = 0;
        } else if (rem_us < -frame_us) {
            if (skip_frames == 0) skip_frames = 1;
            if (rem_us < -frame_us * 3) next_frame_us = now_us;
        } else if (skip_frames > 0) {
            skip_frames--;
        }
    }
    s_emu_is_paused.store(true, std::memory_order_release);


    emu_hal::display_wait_flush();
    s_emu_task = nullptr;
    vTaskDelete(nullptr);
}

// ============================================================
// UI LVGL: TELA DE ROMS + TELA DE JOGO + MENU DE PAUSA
// ============================================================
void make_pill_visual(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, uint32_t col)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_pos(box, x, y);
    lv_obj_set_size(box, w, h);
    lv_obj_set_style_radius(box, h / 2, 0);
    lv_obj_set_style_bg_color(box, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(box, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_clear_flag(box, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *l = lv_label_create(box);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
}

void make_round_visual(lv_obj_t *parent, int cx, int cy, int diam, const char *txt, uint32_t col)
{
    lv_obj_t *btn = lv_obj_create(parent);
    lv_obj_set_pos(btn, cx - diam / 2, cy - diam / 2);
    lv_obj_set_size(btn, diam, diam);
    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(btn, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0xFCA5A5), 0);
    lv_obj_set_style_border_width(btn, 2, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_clear_flag(btn, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *l = lv_label_create(btn);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0);
    lv_obj_center(l);
}

void build_menu_screen(void)
{
    if (!emu_hal::display_lock(500)) return;

    lv_obj_t *old = s_scr_menu;
    s_scr_menu = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s_scr_menu, lv_color_black(), 0);
    lv_obj_clear_flag(s_scr_menu, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *hdr = lv_label_create(s_scr_menu);
    lv_label_set_text(hdr, "NES Emu (Nofrendo)");
    lv_obj_set_style_text_font(hdr, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(hdr, lv_color_hex(0xF87171), 0);
    lv_obj_align(hdr, LV_ALIGN_TOP_MID, 0, 12);

    s_lbl_menu_sub = lv_label_create(s_scr_menu);
    lv_obj_set_style_text_font(s_lbl_menu_sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_menu_sub, lv_color_hex(0x94A3B8), 0);
    lv_obj_align(s_lbl_menu_sub, LV_ALIGN_TOP_MID, 0, 38);

    // Barra compacta de controle externo (ESP-NOW)
    lv_obj_t *b_ctrl = lv_button_create(s_scr_menu);
    lv_obj_set_pos(b_ctrl, 24, 62);
    lv_obj_set_size(b_ctrl, 186, 36);
    lv_obj_set_style_radius(b_ctrl, 10, 0);
    lv_obj_set_style_bg_color(b_ctrl, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_shadow_width(b_ctrl, 0, 0);
    lv_obj_add_event_cb(b_ctrl, [](lv_event_t *) {
        emu_hal::haptic_click();
        emu_hal::ext_pad_set_enabled(!emu_hal::ext_pad_is_enabled());
        update_menu_ctrl_labels();
    }, LV_EVENT_CLICKED, nullptr);
    s_lbl_menu_ctrl = lv_label_create(b_ctrl);
    lv_obj_set_style_text_font(s_lbl_menu_ctrl, &lv_font_montserrat_14, 0);
    lv_obj_center(s_lbl_menu_ctrl);

    lv_obj_t *b_pair = lv_button_create(s_scr_menu);
    lv_obj_set_pos(b_pair, 220, 62);
    lv_obj_set_size(b_pair, 166, 36);
    lv_obj_set_style_radius(b_pair, 10, 0);
    lv_obj_set_style_bg_color(b_pair, lv_color_hex(0x0284C7), 0);
    lv_obj_set_style_shadow_width(b_pair, 0, 0);
    lv_obj_add_event_cb(b_pair, [](lv_event_t *) {
        emu_hal::haptic_click();
        emu_hal::ext_pad_start_pairing(15000);
        update_menu_ctrl_labels();
    }, LV_EVENT_CLICKED, nullptr);
    s_lbl_menu_pair = lv_label_create(b_pair);
    lv_obj_set_style_text_font(s_lbl_menu_pair, &lv_font_montserrat_14, 0);
    lv_obj_center(s_lbl_menu_pair);

    update_menu_ctrl_labels();

    lv_obj_t *list = lv_obj_create(s_scr_menu);
    lv_obj_set_size(list, 376, 326);
    lv_obj_align(list, LV_ALIGN_TOP_MID, 0, 106);
    lv_obj_set_style_bg_opa(list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(list, 0, 0);
    lv_obj_set_style_pad_all(list, 4, 0);
    lv_obj_set_style_pad_row(list, 8, 0);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);

    if (s_roms.empty()) {
        lv_obj_t *hint = lv_label_create(list);
        lv_label_set_text(hint,
            "Nenhuma ROM .nes encontrada.\n"
            "Copie arquivos .nes para /sdcard/roms/nes/ pelo Web Server.");
        lv_obj_set_style_text_font(hint, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_color(hint, lv_color_hex(0x94A3B8), 0);
        lv_label_set_long_mode(hint, LV_LABEL_LONG_WRAP);
        lv_obj_set_width(hint, 352);
    } else {
        for (size_t i = 0; i < s_roms.size(); i++) {
            lv_obj_t *btn = lv_button_create(list);
            lv_obj_set_size(btn, lv_pct(100), 48);
            lv_obj_set_style_radius(btn, 12, 0);
            lv_obj_set_style_bg_color(btn, lv_color_hex(0x111827), 0);
            lv_obj_set_style_border_color(btn, lv_color_hex(0x1E293B), 0);
            lv_obj_set_style_border_width(btn, 1, 0);
            lv_obj_set_user_data(btn, reinterpret_cast<void *>(i));
            lv_obj_add_event_cb(btn, [](lv_event_t *e) {
                auto idx = reinterpret_cast<size_t>(
                    lv_obj_get_user_data(static_cast<lv_obj_t *>(lv_event_get_target(e))));
                emu_hal::haptic_click();
                s_launch_idx.store(static_cast<int>(idx));
            }, LV_EVENT_CLICKED, nullptr);

            lv_obj_t *l = lv_label_create(btn);
            lv_label_set_text(l, s_roms[i].display_name.c_str());
            lv_obj_set_style_text_font(l, &lv_font_montserrat_16, 0);
            lv_obj_set_style_text_color(l, lv_color_white(), 0);
            lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
            lv_obj_set_width(l, 336);
            lv_obj_align(l, LV_ALIGN_LEFT_MID, 6, 0);
        }
    }

    lv_obj_t *btn_exit = lv_button_create(s_scr_menu);
    lv_obj_set_size(btn_exit, 316, 44);
    lv_obj_align(btn_exit, LV_ALIGN_BOTTOM_MID, 0, -24);
    lv_obj_set_style_radius(btn_exit, 12, 0);
    lv_obj_set_style_bg_color(btn_exit, lv_color_hex(0x334155), 0);
    lv_obj_add_event_cb(btn_exit, [](lv_event_t *) {
        s_exit_factory.store(true);
    }, LV_EVENT_CLICKED, nullptr);
    lv_obj_t *el = lv_label_create(btn_exit);
    lv_label_set_text(el, LV_SYMBOL_LEFT " Voltar ao Factory OS");
    lv_obj_set_style_text_font(el, &lv_font_montserrat_16, 0);
    lv_obj_center(el);

    lv_screen_load(s_scr_menu);
    if (old) lv_obj_delete(old);
    emu_hal::display_unlock();
}

void set_pause_status(const char *msg)
{
    if (s_lbl_status) lv_label_set_text(s_lbl_status, msg);
}

void pause_emu_sync(void)
{
    s_paused.store(true, std::memory_order_release);
    if (s_emu_task) {
        int waited = 0;
        while (!s_emu_is_paused.load(std::memory_order_acquire) && waited < 500) {
            vTaskDelay(pdMS_TO_TICKS(5));
            waited += 5;
        }
        if (waited >= 500) {
            ESP_LOGW(kTag, "Timeout aguardando emu_task pausar");
        }
    }
    emu_hal::display_wait_flush();
}

void apply_orientation_surface(bool landscape, bool lvgl_already_paused)
{
    s_landscape.store(landscape, std::memory_order_relaxed);
    if (landscape) {
        if (!lvgl_already_paused) {
            emu_hal::display_pause_lvgl(true);
        }
        s_clear_screen_req.store(true, std::memory_order_release);
    } else {
        if (emu_hal::display_lock(300)) {
            if (s_pause_ov) lv_obj_add_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);
            if (s_scr_play) lv_obj_invalidate(s_scr_play);
            emu_hal::display_unlock();
        }
        emu_hal::display_pause_lvgl(true);
    }
}

void resume_game_from_pause(void)
{
    if (!emu_hal::display_lock(300)) return;
    if (s_pause_ov) lv_obj_add_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);
    emu_hal::display_unlock();

    apply_orientation_surface(emu_hal::ext_pad_is_connected(), false);
    emu_hal::ext_pad_set_status("NES", false);
    s_paused.store(false, std::memory_order_release);
}

void open_pause_menu(void)
{
    pause_emu_sync();
    if (s_audio_sb) xStreamBufferReset(s_audio_sb);
    emu_hal::ext_pad_set_status("NES", true);

    emu_hal::display_pause_lvgl(false);
    if (emu_hal::display_lock(300)) {
        if (s_lbl_vol) lv_label_set_text_fmt(s_lbl_vol, "Volume: %d%%", s_volume_pct);
        if (s_lbl_pal) lv_label_set_text_fmt(s_lbl_pal, "Paleta: %s", kPaletteNames[s_cur_palette]);
        if (s_lbl_pause_ctrl) {
            const char *st = emu_hal::ext_pad_is_connected() ? "OK"
                           : (emu_hal::ext_pad_is_enabled() ? "ON" : "OFF");
            lv_label_set_text_fmt(s_lbl_pause_ctrl, "Ctrl Ext: %s (Toque p/ Parear)", st);
        }
        set_pause_status("Jogo pausado");
        if (s_pause_ov) lv_obj_remove_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);
        if (s_scr_play) lv_obj_invalidate(s_scr_play);
        emu_hal::display_unlock();
    }
}

void build_play_screen(void)
{
    if (!emu_hal::display_lock(500)) return;

    lv_obj_t *old = s_scr_play;
    s_scr_play = lv_obj_create(nullptr);
    lv_obj_set_style_bg_color(s_scr_play, lv_color_black(), 0);
    lv_obj_clear_flag(s_scr_play, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *frame = lv_obj_create(s_scr_play);
    lv_obj_set_pos(frame, kVideoX - 2, kVideoY - 2);
    lv_obj_set_size(frame, kDstW + 4, kDstH + 4);
    lv_obj_set_style_bg_color(frame, lv_color_black(), 0);
    lv_obj_set_style_border_color(frame, lv_color_hex(0x334155), 0);
    lv_obj_set_style_border_width(frame, 1, 0);
    lv_obj_set_style_radius(frame, 0, 0);
    lv_obj_clear_flag(frame, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    make_pill_visual(s_scr_play, 50,  10, 96, 28, "SELECT", 0x1E293B);
    make_pill_visual(s_scr_play, 157, 10, 96, 28, "MENU",   0xB91C1C);
    make_pill_visual(s_scr_play, 264, 10, 96, 28, "START",  0x1E293B);

    lv_obj_t *dp_h = lv_obj_create(s_scr_play);
    lv_obj_set_pos(dp_h, 98 - 66, 418 - 22);
    lv_obj_set_size(dp_h, 132, 44);
    lv_obj_set_style_radius(dp_h, 8, 0);
    lv_obj_set_style_bg_color(dp_h, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_color(dp_h, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(dp_h, 2, 0);
    lv_obj_clear_flag(dp_h, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    lv_obj_t *dp_v = lv_obj_create(s_scr_play);
    lv_obj_set_pos(dp_v, 98 - 22, 418 - 66);
    lv_obj_set_size(dp_v, 44, 132);
    lv_obj_set_style_radius(dp_v, 8, 0);
    lv_obj_set_style_bg_color(dp_v, lv_color_hex(0x1E293B), 0);
    lv_obj_set_style_border_color(dp_v, lv_color_hex(0x475569), 0);
    lv_obj_set_style_border_width(dp_v, 2, 0);
    lv_obj_clear_flag(dp_v, static_cast<lv_obj_flag_t>(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));

    make_round_visual(s_scr_play, 256, 444, 70, "B", 0x991B1B);
    make_round_visual(s_scr_play, 344, 392, 70, "A", 0xDC2626);

    // Overlay de Pausa
    s_pause_ov = lv_obj_create(s_scr_play);
    lv_obj_set_size(s_pause_ov, 344, 434);
    lv_obj_center(s_pause_ov);
    lv_obj_set_style_bg_color(s_pause_ov, lv_color_hex(0x0F172A), 0);
    lv_obj_set_style_border_color(s_pause_ov, lv_color_hex(0xEF4444), 0);
    lv_obj_set_style_border_width(s_pause_ov, 2, 0);
    lv_obj_set_style_radius(s_pause_ov, 18, 0);
    lv_obj_set_style_pad_all(s_pause_ov, 10, 0);
    lv_obj_set_style_pad_row(s_pause_ov, 6, 0);
    lv_obj_set_flex_flow(s_pause_ov, LV_FLEX_FLOW_COLUMN);
    lv_obj_add_flag(s_pause_ov, LV_OBJ_FLAG_HIDDEN);

    s_lbl_status = lv_label_create(s_pause_ov);
    lv_label_set_text(s_lbl_status, "Jogo pausado");
    lv_obj_set_style_text_font(s_lbl_status, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_lbl_status, lv_color_hex(0xF87171), 0);

    auto add_pbtn = [&](const char *txt, uint32_t col, lv_event_cb_t cb) -> lv_obj_t * {
        lv_obj_t *b = lv_button_create(s_pause_ov);
        lv_obj_set_size(b, lv_pct(100), 36);
        lv_obj_set_style_radius(b, 10, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(col), 0);
        lv_obj_set_style_shadow_width(b, 0, 0);
        lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, nullptr);
        lv_obj_t *l = lv_label_create(b);
        lv_label_set_text(l, txt);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_14, 0);
        lv_obj_center(l);
        return l;
    };

    add_pbtn("Continuar", 0x059669, [](lv_event_t *) {
        s_resume_req.store(true);
    });

    s_lbl_vol = add_pbtn("Volume: 75%", 0x1E293B, [](lv_event_t *) {
        s_volume_pct = (s_volume_pct + 25) % 125;
        if (s_lbl_vol) lv_label_set_text_fmt(s_lbl_vol, "Volume: %d%%", s_volume_pct);
    });

    s_lbl_pal = add_pbtn("Paleta: PVM", 0x1E293B, [](lv_event_t *) {
        build_nes_palette((s_cur_palette + 1) % NES_PALETTE_COUNT);
        if (s_lbl_pal) lv_label_set_text_fmt(s_lbl_pal, "Paleta: %s", kPaletteNames[s_cur_palette]);
    });

    s_lbl_pause_ctrl = add_pbtn("Ctrl Ext: Parear", 0x0369A1, [](lv_event_t *) {
        emu_hal::ext_pad_start_pairing(15000);
        set_pause_status("Aguardando controle (15s)...");
    });

    add_pbtn("Salvar Estado", 0x0284C7, [](lv_event_t *) {
        save_battery_sram_if_present();
        std::string p = make_save_path(".sta");
        set_pause_status(state_save(p.c_str()) == 0 ? "Estado salvo!" : "Falha ao salvar");
    });

    add_pbtn("Carregar Estado", 0x4F46E5, [](lv_event_t *) {
        std::string p = make_save_path(".sta");
        set_pause_status(state_load(p.c_str()) == 0 ? "Estado carregado!" : "Sem estado salvo");
    });

    add_pbtn("Resetar Jogo", 0x475569, [](lv_event_t *) {
        s_reset_req.store(true);
    });


    add_pbtn("Trocar ROM", 0x92400E, [](lv_event_t *) {
        s_exit_game.store(true);
    });

    add_pbtn("Voltar ao Factory OS", 0x991B1B, [](lv_event_t *) {
        s_exit_game.store(true);
        s_exit_factory.store(true);
    });

    lv_screen_load(s_scr_play);
    if (old) lv_obj_delete(old);
    emu_hal::display_unlock();
}

// ============================================================
// CICLO DE VIDA DA SESSAO DE JOGO
// ============================================================
void stop_game_session(void)
{
    s_running.store(false);
    s_paused.store(false);

    while (s_emu_task || s_audio_task || s_input_task) {
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    emu_hal::display_pause_lvgl(false);
    emu_hal::audio_stop();

    if (s_audio_sb) {
        vStreamBufferDelete(s_audio_sb);
        s_audio_sb = nullptr;
    }

    if (s_nes) {
        save_battery_sram_if_present();
        nes_shutdown();
        s_nes = nullptr;
    }
    s_landscape.store(false);
    emu_hal::ext_pad_set_status("NES", true);
}

bool start_game_session(const RomEntry &rom)
{
    s_cur_rom_base = rom.display_name;
    s_exit_game.store(false);
    s_menu_req.store(false);
    s_resume_req.store(false);
    s_reset_req.store(false);
    s_emu_is_paused.store(false);
    s_pad_state.store(0);
    s_clear_screen_req.store(false);

    if (!s_nes_vidbuf) {
        size_t vb_sz = static_cast<size_t>(NES_SCREEN_PITCH * NES_SCREEN_HEIGHT);
        s_nes_vidbuf = static_cast<uint8_t *>(
            heap_caps_calloc(1, vb_sz, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (!s_nes_vidbuf) {
            s_nes_vidbuf = static_cast<uint8_t *>(
                heap_caps_calloc(1, vb_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        }
    }
    for (int i = 0; i < 2; i++) {
        if (!s_dma_buf[i]) {
            s_dma_buf[i] = static_cast<uint16_t *>(
                heap_caps_calloc(kDstW * kSliceDstH, sizeof(uint16_t),
                                 MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
        }
    }
    if (!s_nes_vidbuf || !s_dma_buf[0] || !s_dma_buf[1]) {
        ESP_LOGE(kTag, "Memoria insuficiente para buffers de video");
        return false;
    }

    s_nes = nes_init(SYS_DETECT, kAudioRate, true, kFdsBiosPath);
    if (!s_nes) {
        ESP_LOGE(kTag, "nes_init falhou");
        return false;
    }

    int rc = nes_loadfile(rom.full_path.c_str());
    if (rc < 0) {
        ESP_LOGE(kTag, "nes_loadfile falhou (%d): %s", rc, rom.full_path.c_str());
        nes_shutdown();
        s_nes = nullptr;
        return false;
    }

    if (s_nes->cart && s_nes->cart->battery) {
        std::string sav = make_save_path(".sav");
        struct stat st = {};
        if (stat(sav.c_str(), &st) == 0) {
            rom_loadsram(sav.c_str());
        }
    }

    nes_setvidbuf(s_nes_vidbuf);
    s_nes->blit_func = nes_blit_frame;
    ppu_setopt(PPU_LIMIT_SPRITES, 1);
    build_nes_palette(s_cur_palette);

    nes_emulate(false);
    nes_emulate(false);

    s_audio_sb = xStreamBufferCreate(kAudioBufBytes, 512);
    emu_hal::audio_start(kAudioRate);
    emu_hal::audio_set_boost(300); // 5.0x c/ soft-clipper

    build_play_screen();
    apply_orientation_surface(emu_hal::ext_pad_is_connected(), false);
    emu_hal::ext_pad_set_status("NES", false);

    s_paused.store(false);
    s_running.store(true);

    ESP_LOGI(kTag, "Heap interno antes das tasks: livre=%u B, maior_bloco=%u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

    BaseType_t ok_aud = xTaskCreatePinnedToCore(audio_task_fn,      "nes_audio", 4096, nullptr, 5, &s_audio_task, 0);
    BaseType_t ok_inp = xTaskCreatePinnedToCore(input_poll_task_fn, "nes_input", 3072, nullptr, 4, &s_input_task, 0);
    BaseType_t ok_emu = xTaskCreatePinnedToCore(emu_task_fn,        "nes_emu",   8192, nullptr, 5, &s_emu_task,   1);

    if (ok_aud != pdPASS || ok_inp != pdPASS || ok_emu != pdPASS) {
        ESP_LOGE(kTag, "Falha ao criar tasks (aud=%d inp=%d emu=%d, livre=%u B)",
                 (int)ok_aud, (int)ok_inp, (int)ok_emu,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        stop_game_session();
        return false;
    }

    ESP_LOGI(kTag, "NES rodando: %s (%d Hz, land=%d, interno_livre=%u B)",
             rom.display_name.c_str(), s_nes->refresh_rate,
             s_landscape.load() ? 1 : 0,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    return true;

}

} // namespace

extern "C" void app_main(void)
{
    emu_hal::arm_factory_fallback_boot();

    ESP_LOGI(kTag, "Iniciando apt_nes...");
    if (!emu_hal::init()) {
        emu_hal::reboot_to_factory();
    }
    emu_hal::ext_pad_set_status("NES", true);

    apt_splash::SplashScreen splash;
    if (emu_hal::display_lock(500)) {
        splash.show({
            .app_id          = "nes",
            .title           = "NES Emu",
            .subtitle        = "Nintendo 8-bit",
            .fallback_symbol = LV_SYMBOL_PLAY,
            .accent_hex      = 0xEF4444,
            .min_duration_ms = 1300,
        });
        emu_hal::display_unlock();
    }

    scan_roms();
    splash.waitRemaining();
    build_menu_screen();
    if (emu_hal::display_lock(300)) {
        splash.cleanup();
        emu_hal::display_unlock();
    }

    int ui_ticks = 0;

    while (true) {
        if (s_exit_factory.load() && !s_running.load()) {
            emu_hal::reboot_to_factory();
        }

        int launch = s_launch_idx.exchange(-1);
        if (launch >= 0 && launch < static_cast<int>(s_roms.size())) {
            if (!start_game_session(s_roms[launch])) {
                build_menu_screen();
            }
        }

        if (s_running.load()) {
            if (s_menu_req.exchange(false)) {
                if (s_paused.load()) resume_game_from_pause();
                else                 open_pause_menu();
            }

            if (s_resume_req.exchange(false)) {
                if (s_paused.load()) resume_game_from_pause();
            }
            if (s_reset_req.exchange(false)) {
                if (s_nes) nes_reset(true);
                resume_game_from_pause();
            }


            // Alternancia automatica Retrato <-> Paisagem conforme conexao do controle externo
            if (!s_paused.load()) {
                bool want_land = emu_hal::ext_pad_is_connected();
                if (want_land != s_landscape.load(std::memory_order_relaxed)) {
                    ESP_LOGI(kTag, "Alternando orientacao -> land=%d", want_land ? 1 : 0);
                    pause_emu_sync();
                    apply_orientation_surface(want_land, true);
                    s_paused.store(false, std::memory_order_release);
                }
            }

            // Heartbeat de diagnostico (1 Hz)
            // if ((++ui_ticks % 33) == 0) {
            //     uint32_t fps = s_dbg_frames.exchange(0);
            //     ESP_LOGI(kTag, "DBG fps=%u stage=%d slice=%d land=%d conn=%d pause=%d btn=0x%04X",
            //             (unsigned)fps, s_dbg_stage.load(), s_dbg_slice.load(),
            //             s_landscape.load() ? 1 : 0, emu_hal::ext_pad_is_connected() ? 1 : 0,
            //             s_paused.load() ? 1 : 0, (unsigned)emu_hal::ext_pad_get_buttons());
            // }


            if (s_exit_game.exchange(false)) {
                stop_game_session();
                if (s_exit_factory.load()) {
                    emu_hal::reboot_to_factory();
                }
                scan_roms();
                build_menu_screen();
            }
        } else if ((++ui_ticks % 16) == 0) {
            // Atualiza status de pareamento/conexao na tela de ROMs (~500 ms)
            if (emu_hal::display_lock(50)) {
                update_menu_ctrl_labels();
                emu_hal::display_unlock();
            }
            emu_hal::ext_pad_set_status("NES", true);
        }

        vTaskDelay(pdMS_TO_TICKS(30));
    }
}