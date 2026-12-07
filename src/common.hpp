// What Raster Weaver Link and Raster Weaver Targets share: the look, text helpers, small widgets.
#pragma once
#include "plugin.hpp"
#include "osc.hpp"

#include <atomic>
#include <functional>
#include <mutex>
#include <string>

namespace rwl {

// ---- look -------------------------------------------------------------------------------------------
// Colours from Raster Weaver's interface.
const NVGcolor C_FACE = nvgRGB(0x25, 0x23, 0x21);
const NVGcolor C_SILK = nvgRGB(0xe2, 0xd9, 0xc6);
const NVGcolor C_SILK_DIM = nvgRGB(0x9a, 0x91, 0x84);
const NVGcolor C_BRAND = nvgRGB(0xff, 0x6a, 0x3d);
const NVGcolor C_SCREEN = nvgRGB(0x0c, 0x0b, 0x0a);
const NVGcolor C_PLATE = nvgRGB(0xc8, 0xc0, 0xb1);
const NVGcolor C_INK = nvgRGB(0x1c, 0x19, 0x15);
const NVGcolor C_OK = nvgRGB(0x57, 0xd1, 0x8b);
const NVGcolor C_ERR = nvgRGB(0xff, 0x54, 0x66);

// fonts, in the plugin's res/fonts (SIL Open Font License; the licenses are next to them)
const char* const FONT_SANS = "res/fonts/Nunito-Bold.ttf";
const char* const FONT_MONO = "res/fonts/ShareTechMono-Regular.ttf";
const char* const FONT_SEG = "res/fonts/DSEG7ClassicMini-Bold.ttf";

// text sizes (mm)
const float SZ_TITLE = 3.6f;    // module name
const float SZ_SECTION = 3.2f;  // section headings
const float SZ_LABEL = 2.9f;    // control labels
const float SZ_SMALL = 2.7f;    // small labels (columns, notes)
const float SZ_SCREEN = 3.2f;   // target screens
const float SZ_DISPLAY = 3.3f;  // the main display

template <typename TBase = GrayModuleLightWidget>
struct TBrandLight : TBase {
	TBrandLight() { this->addBaseColor(C_BRAND); }
};
using BrandLight = TBrandLight<>;

// Rack's clock and sleep, and a plain pthread, rather than std::chrono, std::thread and condition_variable
// timeouts: on Windows those import 64-bit time functions (clock_gettime64, nanosleep64,
// pthread_cond_timedwait64) that the libwinpthread shipped with Rack 2 lacks when the plugin is built with
// a recent MinGW, and the plugin then fails to load (error 127).
inline double nowSec() { return system::getTime(); }

const float EPS = 0.0005f;          // smallest change of a 0–1 value worth sending
const size_t MAX_PACKET = 1200;     // stays under a network MTU
const double ANSWER_TIMEOUT = 2.5;  // no pong for this long: Raster Weaver isn't answering
const double LEARN_TIMEOUT = 60.0;

enum Range { RANGE_AUTO, RANGE_UNI, RANGE_BI };
const std::vector<std::string> RANGE_LABELS = {"Auto", "0 to 10 V", "\xE2\x88\x92" "5 to 5 V"};

// ---- drawing --------------------------------------------------------------------------------------------
inline std::shared_ptr<window::Font> font(const char* path) { return APP->window->loadFont(asset::plugin(pluginInstance, path)); }

inline void text(NVGcontext* vg, std::shared_ptr<window::Font> f, float xmm, float ymm, const std::string& s, float sizeMm, NVGcolor col, int align = NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE, float spacingMm = 0.f) {
	if (!f) return;
	nvgFontFaceId(vg, f->handle);
	nvgFontSize(vg, mm2px(sizeMm));
	nvgTextLetterSpacing(vg, mm2px(spacingMm));
	nvgTextAlign(vg, align);
	nvgFillColor(vg, col);
	nvgText(vg, mm2px(xmm), mm2px(ymm), s.c_str(), nullptr);
}

inline float textWidthMm(NVGcontext* vg, std::shared_ptr<window::Font> f, const std::string& s, float sizeMm, float spacingMm = 0.f) {
	if (!f) return 0.f;
	nvgFontFaceId(vg, f->handle);
	nvgFontSize(vg, mm2px(sizeMm));
	nvgTextLetterSpacing(vg, mm2px(spacingMm));
	float b[4];
	return nvgTextBounds(vg, 0, 0, s.c_str(), nullptr, b) / mm2px(1.f);
}

// drops one UTF-8 character from the front / back of s
inline void dropFront(std::string& s) { size_t n = 1; while (n < s.size() && (s[n] & 0xc0) == 0x80) n++; s.erase(0, n); }
inline void dropBack(std::string& s) { while (!s.empty() && (s.back() & 0xc0) == 0x80) s.pop_back(); if (!s.empty()) s.pop_back(); }

// Keeps the end of s (the control name is the useful part of an address) within maxMm.
inline std::string fit(NVGcontext* vg, std::shared_ptr<window::Font> f, std::string s, float sizeMm, float maxMm) {
	if (textWidthMm(vg, f, s, sizeMm) <= maxMm) return s;
	while (s.size() > 2) {
		dropFront(s);
		if (textWidthMm(vg, f, ".." + s, sizeMm) <= maxMm) return ".." + s;
	}
	return s;
}
// Keeps the start of s (a name) within maxMm.
inline std::string fitStart(NVGcontext* vg, std::shared_ptr<window::Font> f, std::string s, float sizeMm, float maxMm) {
	if (textWidthMm(vg, f, s, sizeMm) <= maxMm) return s;
	while (s.size() > 1) {
		dropBack(s);
		if (textWidthMm(vg, f, s + "..", sizeMm) <= maxMm) return s + "..";
	}
	return s;
}
// A name with " › " in it keeps its last part whole: "Feedback 2 › Zoom" → "Feedb.. › Zoom"
inline std::string fitName(NVGcontext* vg, std::shared_ptr<window::Font> f, const std::string& s, float sizeMm, float maxMm) {
	if (textWidthMm(vg, f, s, sizeMm) <= maxMm) return s;
	const std::string sep = " \xE2\x80\xBA ";
	size_t at = s.rfind(sep);
	if (at == std::string::npos) return fitStart(vg, f, s, sizeMm, maxMm);
	std::string tail = s.substr(at);
	float room = maxMm - textWidthMm(vg, f, tail, sizeMm);
	if (room < textWidthMm(vg, f, "Abc..", sizeMm)) return fitStart(vg, f, s.substr(at + sep.size()), sizeMm, maxMm);
	return fitStart(vg, f, s.substr(0, at), sizeMm, room) + tail;
}

// Base for the small screens: dark glass in the panel layer, glowing text in the light layer.
struct Screen : Widget {
	void draw(const DrawArgs& args) override {
		nvgBeginPath(args.vg);
		nvgRoundedRect(args.vg, 0, 0, box.size.x, box.size.y, mm2px(0.9f));
		nvgFillColor(args.vg, C_SCREEN);
		nvgFill(args.vg);
		nvgStrokeColor(args.vg, nvgRGBA(0, 0, 0, 170));
		nvgStrokeWidth(args.vg, mm2px(0.3f));
		nvgStroke(args.vg);
	}
	void drawLayer(const DrawArgs& args, int layer) override {
		if (layer == 1) {
			nvgScissor(args.vg, 0, 0, box.size.x, box.size.y);
			drawText(args.vg);
			nvgResetScissor(args.vg);
		}
		Widget::drawLayer(args, layer);
	}
	virtual void drawText(NVGcontext* vg) {}
	float wmm() { return box.size.x / mm2px(1.f); }
	float hmm() { return box.size.y / mm2px(1.f); }
};

// A screw sunk into the dark header strip: there, but not the first thing the eye lands on.
struct QuietScrew : Widget {
	QuietScrew() { box.size = Vec(RACK_GRID_WIDTH, RACK_GRID_WIDTH); }
	void draw(const DrawArgs& args) override {
		NVGcontext* vg = args.vg;
		const Vec c = box.size.div(2);
		const float r = mm2px(1.45f);
		nvgBeginPath(vg);
		nvgCircle(vg, c.x, c.y, r);
		nvgFillColor(vg, nvgRGB(0x2c, 0x29, 0x26));
		nvgFill(vg);
		nvgStrokeColor(vg, nvgRGB(0x12, 0x11, 0x10));
		nvgStrokeWidth(vg, mm2px(0.25f));
		nvgStroke(vg);
		nvgBeginPath(vg);   // a hex socket, barely darker than the head
		for (int k = 0; k < 6; k++) {
			const float a = k * M_PI / 3.f, rr = r * 0.48f;
			if (k == 0) nvgMoveTo(vg, c.x + rr * std::cos(a), c.y + rr * std::sin(a));
			else nvgLineTo(vg, c.x + rr * std::cos(a), c.y + rr * std::sin(a));
		}
		nvgClosePath(vg);
		nvgFillColor(vg, nvgRGB(0x1a, 0x18, 0x16));
		nvgFill(vg);
	}
};

// ---- menus ---------------------------------------------------------------------------------------------

struct CommitField : ui::TextField {
	std::function<void(const std::string&)> commit;
	bool focusOnce = true;
	bool onEnterOnly = false;   // host and port: a half-typed value must not take effect
	CommitField() { box.size.x = mm2px(80.f); }
	void step() override {
		if (focusOnce) { APP->event->setSelectedWidget(this); selectAll(); focusOnce = false; }
		TextField::step();
	}
	void onChange(const ChangeEvent& e) override {
		if (commit && !onEnterOnly) commit(text);
		TextField::onChange(e);
	}
	void onSelectKey(const SelectKeyEvent& e) override {
		if (e.action == GLFW_PRESS && (e.key == GLFW_KEY_ENTER || e.key == GLFW_KEY_KP_ENTER)) {
			if (commit) commit(text);
			if (ui::MenuOverlay* o = getAncestorOfType<ui::MenuOverlay>()) o->requestDelete();
			e.consume(this);
			return;
		}
		TextField::onSelectKey(e);
	}
};

inline std::string clipboardAddress() {
	const char* c = glfwGetClipboardString(APP->window->win);
	std::string s = osc::cleanAddress(c ? c : "");
	return osc::validAddress(s) ? s : "";
}

inline void appendRangeItems(ui::Menu* menu, std::atomic<int>* mode) {
	menu->addChild(createIndexSubmenuItem("Voltage range", RANGE_LABELS,
		[=]() { return (size_t) mode->load(); },
		[=](size_t v) { mode->store((int) v); }));
}

// Where Link sends (Send to, Send rate). Targets modules to its right send to the same place.
struct Connection {
	std::string host = "127.0.0.1";
	int port = 9000;
	int rate = 60;
};
struct ConnectionSource {
	std::mutex cfgMutex;
	Connection cfg;
	std::atomic<uint32_t> cfgVersion{1};
	Connection getConfig() {
		std::lock_guard<std::mutex> lk(cfgMutex);
		return cfg;
	}
	void editConfig(const std::function<void(Connection&)>& f) {
		{
			std::lock_guard<std::mutex> lk(cfgMutex);
			f(cfg);
		}
		cfgVersion++;
	}
	virtual ~ConnectionSource() {}
};

// Adds a Raster Weaver Targets module at the right end of the chain that starts at `from` (Link or Targets).
void addTargetsModule(ModuleWidget* from);

}  // namespace rwl
