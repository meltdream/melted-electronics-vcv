// Targets: CV to any control in Raster Weaver, learned by touching the control there. Raster Weaver Link has
// four, each Raster Weaver Targets module eight; both use what is here.
//
// Threads: the audio thread reads the knobs and CV into atomics and counts triggers; the module's sender
// thread turns them into OSC (collectTargets, askTargets) and reads Raster Weaver's answers (answerTargets);
// the UI thread draws and edits the addresses under tmx.
#pragma once
#include "common.hpp"
#include "udp.hpp"

#include <cmath>
#include <mutex>

namespace rwl {

// The target that is waiting for a control to be touched in Raster Weaver. Raster Weaver waits for one
// sender at a time, so starting Learn anywhere stops it everywhere else. Defined in plugin.cpp.
extern std::atomic<uint32_t> gLearnTicket;

enum TargetMode { MODE_VALUE, MODE_INT, MODE_TRIGGER, NUM_MODES };
const std::vector<std::string> MODE_LABELS = {"A value (BASE and DEPTH)", "A whole number (BASE \xC3\x97 10, CV 1 V per step)", "A trigger, on each pulse at CV"};

// What Raster Weaver said about a target's control (values as Raster Weaver shows them).
struct TargetInfo {
	std::string address, name, base, lo, hi;
	bool found = false;
	bool known() const { return !address.empty(); }
};

struct TargetHost {
	static const int MAX = 8;
	Module* tmod = nullptr;
	int nT = 0, baseP = 0, depthP = 0, cvIn = 0;
	std::atomic<int> firstNumber{1};   // the number target 0 shows (Targets modules continue Link's 1–4)

	// ---- shared with the sender thread ----
	std::atomic<int> mode[MAX];
	std::atomic<float> base[MAX], lo[MAX], hi[MAX], value[MAX];   // 0–1 (value: what is sent)
	std::atomic<bool> live[MAX];        // changed since the patch loaded: may send
	std::atomic<uint32_t> events[MAX];  // trigger mode: pulses at CV
	std::atomic<int> range[MAX];
	std::atomic<bool> bipolarNow[MAX];

	// ---- UI and sender, under tmx ----
	std::mutex tmx;
	std::string addr[MAX];
	TargetInfo info[MAX];
	int learning = -1;
	double learnStart = 0.0;
	uint32_t learnTicket = 0;
	std::atomic<uint32_t> addrVersion{1};

	// ---- audio thread only ----
	dsp::SchmittTrigger trig[MAX];
	bool autoBi[MAX] = {};
	float baseline[MAX] = {};
	bool tBaselined = false;

	TargetHost() {
		for (int t = 0; t < MAX; t++) {
			mode[t] = MODE_VALUE;
			base[t] = lo[t] = hi[t] = value[t] = 0.f;
			live[t] = false;
			events[t] = 0;
			range[t] = RANGE_AUTO;
			bipolarNow[t] = false;
		}
	}
	virtual ~TargetHost() {}
	virtual bool isAnswering() = 0;   // Raster Weaver answers (for the screens)
	virtual bool isSending() { return true; }   // false: a Targets module that isn't next to Link

	void configTargets(Module* m, int n, int baseParam, int depthParam, int cvInput);
	int number(int t) { return firstNumber.load() + t; }

	// ---- UI thread ----
	std::string address(int t) {
		std::lock_guard<std::mutex> lk(tmx);
		return addr[t];
	}
	void setAddress(int t, const std::string& a) {
		{
			std::lock_guard<std::mutex> lk(tmx);
			addr[t] = osc::cleanAddress(a);
		}
		addrVersion++;
	}
	TargetInfo infoOf(int t) {
		std::lock_guard<std::mutex> lk(tmx);
		return info[t];
	}
	// the name Raster Weaver gave the target's control, or its address
	std::string shownName(int t) {
		std::lock_guard<std::mutex> lk(tmx);
		return info[t].found && info[t].address == addr[t] && !info[t].name.empty() ? info[t].name : addr[t];
	}
	void startLearn(int t) {
		std::lock_guard<std::mutex> lk(tmx);
		learning = t;
		learnStart = nowSec();
		learnTicket = ++gLearnTicket;
	}
	void cancelLearn() {
		std::lock_guard<std::mutex> lk(tmx);
		learning = -1;
	}
	int learningTarget() {
		std::lock_guard<std::mutex> lk(tmx);
		return learning;
	}
	void clearTargets() {
		{
			std::lock_guard<std::mutex> lk(tmx);
			for (auto& a : addr) a.clear();
			learning = -1;
		}
		addrVersion++;
	}
	void resetTargets() {
		clearTargets();
		for (int t = 0; t < MAX; t++) { mode[t] = MODE_VALUE; range[t] = RANGE_AUTO; }
	}

	json_t* targetsToJson() {
		json_t* ts = json_array();
		std::lock_guard<std::mutex> lk(tmx);
		for (int t = 0; t < nT; t++) {
			json_t* j = json_object();
			json_object_set_new(j, "address", json_string(addr[t].c_str()));
			json_object_set_new(j, "mode", json_integer(mode[t]));
			json_object_set_new(j, "range", json_integer(range[t]));
			json_array_append_new(ts, j);
		}
		return ts;
	}
	// legacyRanges: Link before 2.0 kept the targets' ranges in its own "ranges" list, from legacyAt
	void targetsFromJson(json_t* ts, json_t* legacyRanges = nullptr, int legacyAt = 0) {
		{
			std::lock_guard<std::mutex> lk(tmx);
			for (int t = 0; t < nT; t++) {
				json_t* j = json_array_get(ts, t);
				json_t* a = json_object_get(j, "address");
				addr[t] = json_is_string(a) ? osc::cleanAddress(json_string_value(a)) : "";
				mode[t] = j ? clamp((int) json_integer_value(json_object_get(j, "mode")), 0, NUM_MODES - 1) : MODE_VALUE;
				json_t* r = json_object_get(j, "range");
				if (!r && legacyRanges) r = json_array_get(legacyRanges, legacyAt + t);
				range[t] = clamp((int) json_integer_value(r), 0, 2);
			}
		}
		addrVersion++;
	}

	// ---- audio thread ----
	// Auto reads 0–10 V until the cable goes below −0.2 V, then −5–5 V until it is unplugged.
	bool targetBipolar(int t, Input& in) {
		const int m = range[t].load(std::memory_order_relaxed);
		if (!in.isConnected()) autoBi[t] = false;
		else if (m == RANGE_AUTO && in.getVoltage() < -0.2f) autoBi[t] = true;
		const bool b = m == RANGE_BI || (m == RANGE_AUTO && autoBi[t]);
		bipolarNow[t].store(b, std::memory_order_relaxed);
		return b;
	}
	void processTargetTriggers() {   // every sample: short pulses must not be missed
		for (int t = 0; t < nT; t++)
			if (mode[t].load(std::memory_order_relaxed) == MODE_TRIGGER && trig[t].process(tmod->inputs[cvIn + t].getVoltage(), 0.1f, 1.f))
				events[t].fetch_add(1, std::memory_order_relaxed);
	}
	// BASE plus the CV scaled by DEPTH: 0–10 V moves from BASE to BASE + DEPTH, −5–5 V moves around BASE by
	// ± DEPTH
	void controlTargets() {
		for (int t = 0; t < nT; t++) {
			Input& in = tmod->inputs[cvIn + t];
			const bool b = targetBipolar(t, in);
			const float bs = tmod->params[baseP + t].getValue(), depth = tmod->params[depthP + t].getValue();
			const float u = in.isConnected() ? in.getVoltage() * (b ? 0.2f : 0.1f) : 0.f;
			const float v = bs + depth * u;
			float l = bs, h = bs;
			if (in.isConnected()) {
				l = b ? bs - std::fabs(depth) : std::min(bs, bs + depth);
				h = b ? bs + std::fabs(depth) : std::max(bs, bs + depth);
			}
			base[t].store(bs, std::memory_order_relaxed);
			lo[t].store(clamp(l, 0.f, 1.f), std::memory_order_relaxed);
			hi[t].store(clamp(h, 0.f, 1.f), std::memory_order_relaxed);
			const float x = mode[t].load(std::memory_order_relaxed) == MODE_INT ? (float) clamp((int) std::round(v * 10.f), 0, 9999) : clamp(v, 0.f, 1.f);
			value[t].store(x, std::memory_order_relaxed);
			if (!tBaselined) baseline[t] = x;
			else if (!live[t].load(std::memory_order_relaxed) && std::fabs(x - baseline[t]) > 1e-4f) live[t].store(true, std::memory_order_relaxed);
		}
		tBaselined = true;
	}

	// ---- sender thread ----
	struct Sending {
		std::string addr[MAX];
		uint32_t seenAddr = 0;
		float last[MAX];
		uint32_t seenEv[MAX];
		double lastDescribe[MAX];
		float described[MAX][3];
		int learnSentFor = -1;
		double lastLearnSent = -1e9;
	};
	void forgetDescribed(Sending& s, int t) {
		s.lastDescribe[t] = -1e9;
		for (float& x : s.described[t]) x = NAN;
	}
	void startSending(Sending& s) {
		for (int t = 0; t < MAX; t++) {
			s.last[t] = NAN;
			s.seenEv[t] = events[t].load();
			forgetDescribed(s, t);
		}
	}
	// picks up edited addresses; a new address is sent and described at once
	void syncAddresses(Sending& s) {
		const uint32_t v = addrVersion.load();
		if (v == s.seenAddr) return;
		std::lock_guard<std::mutex> lk(tmx);
		for (int t = 0; t < nT; t++)
			if (addr[t] != s.addr[t]) { s.addr[t] = addr[t]; s.last[t] = NAN; forgetDescribed(s, t); }
		s.seenAddr = v;
	}
	void forgetAllDescribed(Sending& s) { for (int t = 0; t < MAX; t++) forgetDescribed(s, t); }
	void resendTargets(Sending& s) {   // everything again (Raster Weaver restarted, or RESEND)
		for (int t = 0; t < nT; t++) { live[t] = true; s.last[t] = NAN; }
	}
	// values that changed and pending triggers (always consumed, so nothing bursts out later)
	void collectTargets(Sending& s, std::vector<osc::Message>& msgs, bool ok) {
		for (int t = 0; t < nT; t++) {
			const uint32_t n = events[t].load(std::memory_order_relaxed);
			const uint32_t d = std::min<uint32_t>(n - s.seenEv[t], 4);
			s.seenEv[t] = n;
			const bool valid = osc::validAddress(s.addr[t]);
			for (uint32_t k = 0; ok && valid && k < d; k++) msgs.push_back(osc::Message::bang(s.addr[t]));
			const int m = mode[t].load();
			if (!ok || !valid || m == MODE_TRIGGER || !live[t].load(std::memory_order_relaxed)) continue;
			const float x = value[t].load(std::memory_order_relaxed);
			const bool fresh = std::isnan(s.last[t]);
			if (m == MODE_INT) { if (fresh || std::fabs(x - s.last[t]) >= 0.5f) { msgs.push_back(osc::Message::integer(s.addr[t], (int) x)); s.last[t] = x; } }
			else if (fresh || std::fabs(x - s.last[t]) >= EPS) { msgs.push_back(osc::Message::flt(s.addr[t], x)); s.last[t] = x; }
		}
	}
	// questions: the names and units of the targets (when Raster Weaver answers: at once for a target whose
	// knobs moved, every 2 s otherwise), and learn
	void askTargets(Sending& s, std::vector<osc::Message>& aux, bool answering, double now) {
		if (answering) {
			for (int t = 0; t < nT; t++) {
				if (!osc::validAddress(s.addr[t])) continue;
				const float val[3] = {base[t].load(), lo[t].load(), hi[t].load()};
				bool moved = false;
				for (int k = 0; k < 3; k++) moved |= !(std::fabs(val[k] - s.described[t][k]) < 0.0015f);
				if ((moved && now - s.lastDescribe[t] >= 0.1) || now - s.lastDescribe[t] >= 2.0) {
					osc::Message d;
					d.address = "/rw/describe";
					d.add(osc::Value::str(s.addr[t]));
					for (int k = 0; k < 3; k++) { d.add(osc::Value::flt(val[k])); s.described[t][k] = val[k]; }
					aux.push_back(d);
					s.lastDescribe[t] = now;
				}
			}
		}
		int l;
		{
			std::lock_guard<std::mutex> lk(tmx);
			if (learning >= 0 && (now - learnStart > LEARN_TIMEOUT || learnTicket != gLearnTicket.load())) learning = -1;
			l = learning;
		}
		if (l >= 0) {
			if (s.learnSentFor != l || now - s.lastLearnSent >= 1.0) { aux.push_back(osc::Message::integer("/rw/learn", 1)); s.lastLearnSent = now; s.learnSentFor = l; }
		}
		else if (s.learnSentFor >= 0) {
			aux.push_back(osc::Message::integer("/rw/learn", 0));
			s.learnSentFor = -1;
		}
	}
	void stopSending(Sending& s, UdpSender& udp) {   // removed while learning: Raster Weaver stops waiting
		if (s.learnSentFor < 0) return;
		std::vector<uint8_t> p;
		osc::encode(p, osc::Message::integer("/rw/learn", 0));
		std::string e;
		udp.send(p.data(), p.size(), e);
	}
	// /rw/described and /rw/learned
	void answerTargets(const osc::Message& m) {
		if (m.address == "/rw/described") {
			const std::string a = m.text(0);
			std::lock_guard<std::mutex> lk(tmx);
			for (int t = 0; t < nT; t++) {
				if (addr[t] != a) continue;
				TargetInfo& i = info[t];
				i.address = a;
				i.found = m.number(1) != 0.f;
				i.name = m.text(2);
				i.base = m.text(3);
				i.lo = m.text(4);
				i.hi = m.text(5);
			}
		}
		else if (m.address == "/rw/learned") {
			// no arguments: cancelled in Raster Weaver (Esc), or another module started learning
			int t;
			const std::string a = osc::cleanAddress(m.text(0));
			const bool got = !m.args.empty() && osc::validAddress(a);
			{
				std::lock_guard<std::mutex> lk(tmx);
				t = learning;
				learning = -1;
				if (t >= 0 && got) {
					addr[t] = a;
					info[t] = TargetInfo();
					info[t].address = a;
					info[t].name = m.text(1);
					info[t].found = true;
				}
			}
			if (t >= 0 && got) {
				addrVersion++;
				mode[t] = MODE_VALUE;
				// BASE starts where the control is now, so touching BASE moves it from there instead of jumping
				if (m.args.size() >= 3 && m.args[2].type != 's') tmod->params[baseP + t].setValue(clamp(m.number(2), 0.f, 1.f));
			}
		}
	}
};

// ---- UI ------------------------------------------------------------------------------------------------

inline TargetHost* hostOf(Module* m) { return dynamic_cast<TargetHost*>(m); }

// BASE and DEPTH say what they do in the control's own units once Raster Weaver has answered.
struct BaseQuantity : ParamQuantity {
	int index(TargetHost* h) { return paramId - h->baseP; }
	std::string getDisplayValueString() override {
		TargetHost* h = hostOf(module);
		if (!h) return ParamQuantity::getDisplayValueString();
		const int t = index(h), m = h->mode[t].load();
		if (m == MODE_INT) return string::f("%d", (int) std::round(getValue() * 10.f));
		if (m == MODE_TRIGGER) return "not used (trigger)";
		TargetInfo i = h->infoOf(t);
		if (i.found && i.address == h->address(t) && !i.base.empty()) return i.base + string::f("  (%.3f)", getValue());
		return ParamQuantity::getDisplayValueString();
	}
	// typing a value: a number is 0–1 (what is sent); the shown text "1.00 ×  (0.500)" keeps its 0–1 part
	void setDisplayValueString(std::string s) override {
		size_t a = s.find('(');
		if (a != std::string::npos) {
			size_t b = s.find(')', a);
			s = s.substr(a + 1, b == std::string::npos ? std::string::npos : b - a - 1);
		}
		ParamQuantity::setDisplayValueString(s);
	}
	std::string getLabel() override {
		TargetHost* h = hostOf(module);
		if (!h) return ParamQuantity::getLabel();
		const int t = index(h);
		std::string name = h->shownName(t);
		return name.empty() ? string::f("Target %d", h->number(t)) : name + string::f(" (target %d)", h->number(t));
	}
};

struct DepthQuantity : ParamQuantity {
	int index(TargetHost* h) { return paramId - h->depthP; }
	std::string getDisplayValueString() override {
		std::string s = ParamQuantity::getDisplayValueString();
		TargetHost* h = hostOf(module);
		if (!h) return s;
		const int t = index(h);
		if (h->mode[t].load() != MODE_VALUE) return s;
		TargetInfo i = h->infoOf(t);
		if (i.found && i.address == h->address(t) && !i.lo.empty() && module->inputs[h->cvIn + t].isConnected())
			return s + "  (" + i.lo + " to " + i.hi + ")";   // the tooltip has room for words
		return s;
	}
	void setDisplayValueString(std::string s) override {
		size_t a = s.find("  (");
		ParamQuantity::setDisplayValueString(a == std::string::npos ? s : s.substr(0, a));
	}
	std::string getLabel() override {
		TargetHost* h = hostOf(module);
		return h ? string::f("Target %d CV depth", h->number(index(h))) : ParamQuantity::getLabel();
	}
};

// A target's CV jack says how it reads the cable.
struct TargetCvInfo : PortInfo {
	std::string getName() override {
		TargetHost* h = hostOf(module);
		return h ? string::f("Target %d CV", h->number(portId - h->cvIn)) : PortInfo::getName();
	}
	std::string getDescription() override {
		TargetHost* h = hostOf(module);
		if (!h) return "";
		const int t = portId - h->cvIn;
		if (h->mode[t].load() == MODE_TRIGGER) return "Sends a trigger on each pulse.";
		const int m = h->range[t].load();
		const bool b = h->bipolarNow[t].load();
		std::string how = b ? "\xE2\x88\x92" "5 to 5 V moves BASE up and down by DEPTH." : "0 to 10 V moves from BASE to BASE + DEPTH.";
		std::string modeText = m != RANGE_AUTO ? "Range: " + RANGE_LABELS[m] + "."
			: b ? "Range: auto, reading \xE2\x88\x92" "5 to 5 V (the cable went negative)."
			: "Range: auto, reading 0 to 10 V (\xE2\x88\x92" "5 to 5 V once the cable goes negative).";
		return how + " Values stop at 0 and 1.\n" + modeText + " Right-click to change.";
	}
};

inline void TargetHost::configTargets(Module* m, int n, int baseParam, int depthParam, int cvInput) {
	tmod = m;
	nT = n;
	baseP = baseParam;
	depthP = depthParam;
	cvIn = cvInput;
	for (int t = 0; t < n; t++) {
		m->configParam<BaseQuantity>(baseParam + t, 0.f, 1.f, 0.f, string::f("Target %d", t + 1));
		m->configParam<DepthQuantity>(depthParam + t, -1.f, 1.f, 1.f, string::f("Target %d CV depth", t + 1), "%", 0.f, 100.f);
		m->configInput<TargetCvInfo>(cvInput + t, string::f("Target %d CV", t + 1));
	}
}

inline void appendTargetItems(ui::Menu* menu, TargetHost* h, int i) {
	const std::string cur = h->address(i);
	const TargetInfo info = h->infoOf(i);
	auto set = [=](const std::string& a) { h->setAddress(i, a); };
	const std::string clip = clipboardAddress();
	menu->addChild(createMenuLabel(string::f("Target %d", h->number(i)) + (info.found && info.address == cur && !info.name.empty() ? ": " + info.name : "")));
	const bool learning = h->learningTarget() == i;
	menu->addChild(createMenuItem(learning ? "Stop learning" : "Learn", learning ? "" : "then touch a control in Raster Weaver", [=]() { if (learning) h->cancelLearn(); else h->startLearn(i); }));
	menu->addChild(createMenuItem("Paste OSC address", clip.empty() ? "nothing to paste" : clip, [=]() { set(clip); }, clip.empty()));
	menu->addChild(createMenuLabel("(In Raster Weaver: right-click a control \xE2\x80\xBA Copy OSC address)"));
	menu->addChild(new ui::MenuSeparator);
	menu->addChild(createMenuLabel("Or type it:"));
	CommitField* f = new CommitField;
	f->text = cur;
	f->placeholder = "/rw/feedback/zoom";
	f->commit = set;
	menu->addChild(f);
	menu->addChild(new ui::MenuSeparator);
	menu->addChild(createIndexSubmenuItem("Sends", MODE_LABELS,
		[=]() { return (size_t) h->mode[i].load(); },
		[=](size_t v) { h->mode[i] = (int) v; }));
	appendRangeItems(menu, &h->range[i]);
	menu->addChild(createMenuItem("Clear", "", [=]() { set(""); }, cur.empty()));
}

// The targets in the module menu, one submenu each, and Clear all.
inline void appendTargetList(ui::Menu* menu, TargetHost* h) {
	bool any = false;
	for (int t = 0; t < h->nT; t++) {
		std::string shown = h->shownName(t);
		any |= !shown.empty();
		menu->addChild(createSubmenuItem(string::f("Target %d", h->number(t)), shown.empty() ? "not set" : shown, [=](ui::Menu* sub) { appendTargetItems(sub, h, t); }));
	}
	menu->addChild(createMenuItem("Clear all targets", "", [=]() { h->clearTargets(); }, !any));
}

// A target: click to learn (then touch a control in Raster Weaver), right-click for the menu, hover and
// Ctrl/Cmd+V to paste an address, Backspace to clear. One line on Link (name and range side by side), two
// on Targets (name above, range below).
struct TargetScreen : Screen {
	TargetHost* host = nullptr;
	int index = 0;
	bool twoLines = false;
	// the module browser
	const char* previewName = "";
	const char* previewRange = "";

	void onButton(const ButtonEvent& e) override {
		if (host && e.action == GLFW_PRESS && e.button == GLFW_MOUSE_BUTTON_LEFT) {
			if (host->learningTarget() == index) host->cancelLearn();
			else host->startLearn(index);
			e.consume(this);
			return;
		}
		if (host && e.action == GLFW_PRESS && e.button == GLFW_MOUSE_BUTTON_RIGHT) {
			appendTargetItems(createMenu(), host, index);
			e.consume(this);
			return;
		}
		Screen::onButton(e);
	}
	void onHoverKey(const HoverKeyEvent& e) override {
		if (host && e.action == GLFW_PRESS) {
			if (e.key == GLFW_KEY_V && (e.mods & RACK_MOD_MASK) == RACK_MOD_CTRL) {
				std::string clip = clipboardAddress();
				if (!clip.empty()) host->setAddress(index, clip);
				e.consume(this);
				return;
			}
			if ((e.key == GLFW_KEY_BACKSPACE || e.key == GLFW_KEY_DELETE) && (e.mods & RACK_MOD_MASK) == 0) { host->cancelLearn(); host->setAddress(index, ""); e.consume(this); return; }
			if (e.key == GLFW_KEY_ESCAPE && host->learningTarget() == index) { host->cancelLearn(); e.consume(this); return; }
		}
		Screen::onHoverKey(e);
	}

	void drawText(NVGcontext* vg) override {
		auto f = font(FONT_MONO);
		if (!f) return;
		// one line has less room: a little smaller there
		const float size = twoLines ? SZ_SCREEN : SZ_SCREEN - 0.2f, w = wmm(), h = hmm();
		const float y1 = twoLines ? h * 0.3f : h / 2 - 0.25f, y2 = twoLines ? h * 0.66f : y1;
		const std::string num = std::to_string(host ? host->number(index) : index + 1);
		const float ax = 1.5f + textWidthMm(vg, f, num, size) + 1.2f;   // where the text starts, after the number
		auto bar = [&](float l, float hh, float v) {
			const float x = mm2px(ax), bw = box.size.x - mm2px(ax + 1.4f), by = box.size.y - mm2px(1.05f);
			nvgBeginPath(vg);
			nvgRect(vg, x + bw * l, by, std::max(bw * (hh - l), mm2px(0.3f)), mm2px(0.5f));
			nvgFillColor(vg, nvgTransRGBA(C_BRAND, 70));
			nvgFill(vg);
			nvgBeginPath(vg);
			nvgRect(vg, x + bw * clamp(v, 0.f, 1.f) - mm2px(0.35f), by - mm2px(0.25f), mm2px(0.7f), mm2px(1.0f));
			nvgFillColor(vg, C_BRAND);
			nvgFill(vg);
		};
		auto left = [&](float y, const std::string& s, NVGcolor c, float sz) { text(vg, f, ax, y, s, sz, c, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE); };
		auto right = [&](float y, const std::string& s, NVGcolor c) { text(vg, f, w - 1.4f, y, s, size, c, NVG_ALIGN_RIGHT | NVG_ALIGN_MIDDLE); };
		text(vg, f, 1.5f, y1, num, size, !host || host->isSending() ? C_BRAND : C_SILK_DIM, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
		const float full = w - ax - 1.2f;
		// a hint: one line, or split over two
		auto hint = [&](const std::string& a, const std::string& b, NVGcolor c) {
			if (twoLines) { left(y1, fitStart(vg, f, a, size, full), c, size); left(y2, fitStart(vg, f, b, size, full), c, size); }
			else {
				const float sz = textWidthMm(vg, f, a + " " + b, size) <= full ? size : size * 0.88f;
				left(y1, fitStart(vg, f, a + " " + b, sz, full), c, sz);
			}
		};

		if (!host) {
			if (!previewName[0]) { hint("click, then touch", "a control", C_SILK_DIM); return; }
			left(y1, previewName, C_SILK, size);
			right(y2, previewRange, C_BRAND);
			bar(0.3f, 0.6f, 0.45f);
			return;
		}

		if (!host->isSending()) {   // drawn dim: nothing goes out
			const std::string a = host->address(index);
			if (a.empty()) hint("click, then touch", "a control", nvgTransRGBA(C_SILK_DIM, 120));
			else left(y1, fit(vg, f, a, size, full), C_SILK_DIM, size);
			return;
		}
		const double now = nowSec();
		const std::string a = host->address(index);
		const TargetInfo i = host->infoOf(index);
		const bool answering = host->isAnswering();
		if (host->learningTarget() == index) {
			const bool on = std::fmod(now, 0.8) < 0.55;
			if (answering) hint("touch a control", "in Raster Weaver", on ? C_BRAND : nvgTransRGBA(C_BRAND, 90));
			else hint("Raster Weaver", "isn't answering", C_ERR);
			return;
		}
		if (a.empty()) { hint("click, then touch", "a control", C_SILK_DIM); return; }
		const int m = host->mode[index].load();
		const float v = host->value[index].load();
		const bool known = answering && i.known() && i.address == a;
		const bool valid = osc::validAddress(a), missing = known && !i.found;
		const bool cv = host->tmod->inputs[host->cvIn + index].isConnected();
		std::string val;
		if (!valid || missing) val = "";
		else if (m == MODE_TRIGGER) val = "TRIG";
		else if (m == MODE_INT) val = string::f("%d", (int) v);
		else if (known && !i.base.empty()) val = cv && i.lo != i.hi ? i.lo + "\xE2\x80\xA6" + i.hi : i.base;
		else val = string::f("%.2f", v);
		val = fitStart(vg, f, val, size, twoLines ? full : 22.f);
		const float room = twoLines ? full : full - textWidthMm(vg, f, val, size) - 1.4f;
		if (!valid) { if (twoLines) hint("invalid address", a, C_ERR); else left(y1, fit(vg, f, "invalid " + a, size, full), C_ERR, size); return; }
		if (missing) { if (twoLines) hint("not found:", a, C_ERR); else left(y1, fit(vg, f, "not found: " + a, size, full), C_ERR, size); return; }
		const std::string name = known && !i.name.empty() ? fitName(vg, f, i.name, size, room) : fit(vg, f, a, size, room);
		left(y1, name, C_SILK, size);
		right(y2, val, C_BRAND);
		if (m == MODE_VALUE) bar(host->lo[index].load(), host->hi[index].load(), v);
	}
};

struct TargetKnob : RoundSmallBlackKnob {
	void appendContextMenu(ui::Menu* menu) override {
		if (TargetHost* h = hostOf(module)) { menu->addChild(new ui::MenuSeparator); appendTargetItems(menu, h, paramId - h->baseP); }
	}
};
struct TargetPort : PJ301MPort {
	void appendContextMenu(ui::Menu* menu) override {
		if (TargetHost* h = hostOf(module)) { menu->addChild(new ui::MenuSeparator); appendTargetItems(menu, h, portId - h->cvIn); }
	}
};

}  // namespace rwl
