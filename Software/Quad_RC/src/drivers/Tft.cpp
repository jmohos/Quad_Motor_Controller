#include "Tft.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <SPI.h>
#include <stdarg.h>
#include "../board/Board.h"
#include "../ui/Theme.h"

static Adafruit_ST7735 g_tft(&SPI, Board::TFT_CS, Board::TFT_DC, Board::TFT_RST);

Tft::Slot Tft::_slot[Tft::MAX_SLOTS];
bool      Tft::_ready = false;
uint16_t  Tft::_bannerBg = 0xFFFF;
char      Tft::_bannerLeft[12] = {0};
char      Tft::_bannerRight[12] = {0};

void Tft::begin() {
    SPI.setSCK(Board::TFT_SCK);
    SPI.setTX(Board::TFT_MOSI);
    SPI.begin();

    g_tft.initR(INITR_BLACKTAB);          // 128x160 panel variant on this board
    // SPI0 cannot run without an RX pin, so SPI.begin() (here and again
    // inside initR) claims its default MISO, GPIO16 - which is RS485 TX.
    // The panel is write-only, so hand the pin back to UART0; without this
    // the station's replies go out as a solid space on the bus.
    gpio_set_function(Board::RS485_TX, GPIO_FUNC_UART);
    g_tft.setSPISpeed(Board::TFT_SPI_HZ);
    g_tft.setRotation(0);                 // portrait, 128 wide x 160 tall
    g_tft.fillScreen(Theme::BG);
    g_tft.setTextWrap(false);

    invalidate();
    _ready = true;
}

void Tft::clear() {
    if (!_ready) return;
    g_tft.fillScreen(Theme::BG);
    invalidate();
}

void Tft::invalidate() {
    for (uint8_t i = 0; i < MAX_SLOTS; i++) _slot[i].used = false;
    _bannerBg = 0xFFFF;             // sentinel: forces a full banner repaint
    _bannerLeft[0] = _bannerRight[0] = '\0';
}

void Tft::banner(const char* left, const char* right, uint16_t bg) {
    if (!_ready) return;
    // Repainted as a whole whenever anything in it changes. Painting the two
    // halves independently is what broke the first version: a size-2 state
    // name is up to 72 px wide, so a fixed half-width erase for the station
    // text cut the tail off HOMING and MANUAL, and the cached left text was
    // never redrawn to repair it. The banner is small enough (~4.6 KB) that
    // an all-or-nothing repaint is cheaper than reasoning about overlap, and
    // it still only happens when the text or colour actually changes.
    bool changed = (bg != _bannerBg) ||
                   strncmp(left,  _bannerLeft,  sizeof(_bannerLeft))  != 0 ||
                   strncmp(right, _bannerRight, sizeof(_bannerRight)) != 0;
    if (!changed) return;

    g_tft.fillRect(0, 0, W, BANNER_H, bg);
    g_tft.setTextColor(Theme::ON_BANNER);

    g_tft.setTextSize(2);
    g_tft.setCursor(3, 2);
    g_tft.print(left);

    int16_t w = (int16_t)strlen(right) * CHAR_W;
    g_tft.setTextSize(1);
    g_tft.setCursor(W - w - 3, 6);
    g_tft.print(right);

    _bannerBg = bg;
    snprintf(_bannerLeft,  sizeof(_bannerLeft),  "%s", left);
    snprintf(_bannerRight, sizeof(_bannerRight), "%s", right);
}

void Tft::titleBar(const char* text) {
    if (!_ready) return;
    static char last[24] = {0};
    if (strncmp(text, last, sizeof(last)) == 0 && _slot[MAX_SLOTS - 1].used) return;
    g_tft.fillRect(0, TITLE_Y, W, TITLE_H, Theme::BG);
    g_tft.drawFastHLine(0, TITLE_Y + TITLE_H - 1, W, Theme::RULE);
    g_tft.setTextColor(Theme::LABEL);
    g_tft.setTextSize(1);
    g_tft.setCursor(2, TITLE_Y + 2);
    g_tft.print(text);
    snprintf(last, sizeof(last), "%s", text);
    _slot[MAX_SLOTS - 1].used = true;      // cleared by invalidate()
}

void Tft::rule(int16_t y) {
    if (!_ready) return;
    g_tft.drawFastHLine(0, y, W, Theme::RULE);
}

void Tft::text(int16_t x, int16_t y, uint8_t size, uint16_t fg, const char* s) {
    if (!_ready) return;
    g_tft.setTextColor(fg);
    g_tft.setTextSize(size);
    g_tft.setCursor(x, y);
    g_tft.print(s);
}

void Tft::field(uint8_t slot, int16_t x, int16_t y, uint8_t size,
                uint16_t fg, uint8_t widthChars, const char* fmt, ...) {
    if (!_ready || slot >= MAX_SLOTS) return;

    char buf[22];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    Slot& s = _slot[slot];
    if (s.used && s.colour == fg && strncmp(s.text, buf, sizeof(s.text)) == 0) {
        return;                      // nothing changed - the expensive case avoided
    }

    g_tft.fillRect(x, y, (int16_t)widthChars * CHAR_W * size, CHAR_H * size, Theme::BG);
    g_tft.setTextColor(fg);
    g_tft.setTextSize(size);
    g_tft.setCursor(x, y);
    g_tft.print(buf);

    snprintf(s.text, sizeof(s.text), "%s", buf);
    s.colour = fg;
    s.used = true;
}

void Tft::dot(uint8_t slot, int16_t x, int16_t y, uint16_t colour) {
    if (!_ready || slot >= MAX_SLOTS) return;
    Slot& s = _slot[slot];
    if (s.used && s.colour == colour) return;
    g_tft.fillCircle(x, y, 3, colour);
    s.colour = colour;
    s.text[0] = '\0';
    s.used = true;
}
