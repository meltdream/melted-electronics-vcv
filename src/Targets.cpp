// Raster Weaver Targets: eight more targets for Raster Weaver Link. Placed to the right of Link (or of another
// Targets module, so they chain), it sends where Link sends: Link's Send to and Send rate apply to the whole
// chain. Its numbers continue Link's: the first Targets module is 5–12, the next 13–20.
//
// Each module talks to Raster Weaver itself, on its own socket and thread (pings, names, learn), so a
// module can be added, copied or deleted without the others noticing. From Link it only takes where to send,
// read on the audio thread through the expander chain (never across threads by pointer).
#include "targets.hpp"

#include <pthread.h>   // not std::thread: see nowSec()

using namespace rwl;

namespace {
const int N = 8;
const int MAX_CHAIN = 32;
}

struct Targets : Module, TargetHost {
	enum ParamId { ENUMS(BASE_PARAM, N), ENUMS(DEPTH_PARAM, N), PARAMS_LEN };
	enum InputId { ENUMS(CV_INPUT, N), INPUTS_LEN };

	// where to send: copied from Link on the audio thread
	std::mutex cmx;
	Connection conn;
	std::atomic<uint32_t> connVersion{0};
	std::atomic<bool> attached{false};
	std::atomic<double> lastPong{-1e9};
	std::atomic<bool> resendRequest{false};

	pthread_t sender;
	bool senderStarted = false;
	std::atomic<bool> running{true};

	// audio thread only
	dsp::ClockDivider controlDiv, chainDiv;
	ConnectionSource* seenLink = nullptr;
	uint32_t seenLinkCfg = 0;

	Targets() {
		config(PARAMS_LEN, INPUTS_LEN, 0, 0);
		configTargets(this, N, BASE_PARAM, DEPTH_PARAM, CV_INPUT);
		firstNumber = 5;
		controlDiv.setDivision(32);
		chainDiv.setDivision(512);
		senderStarted = pthread_create(&sender, nullptr, [](void* self) -> void* { static_cast<Targets*>(self)->senderLoop(); return nullptr; }, this) == 0;
	}
	~Targets() override {
		running = false;
		if (senderStarted) pthread_join(sender, nullptr);
	}

	bool isAnswering() override { return attached && nowSec() - lastPong.load() < ANSWER_TIMEOUT; }
	bool isSending() override { return attached; }

	void onReset() override { resetTargets(); }
	json_t* dataToJson() override {
		json_t* root = json_object();
		json_object_set_new(root, "targets", targetsToJson());
		return root;
	}
	void dataFromJson(json_t* root) override { targetsFromJson(json_object_get(root, "targets")); }

	void process(const ProcessArgs& args) override {
		processTargetTriggers();
		if (controlDiv.process()) controlTargets();
		if (chainDiv.process()) findLink();
	}

	// Walks left over Targets modules to Link: the numbers this module shows, and where Link sends.
	void findLink() {
		Module* m = leftExpander.module;
		int k = 0;
		while (m && m->model == modelTargets && k < MAX_CHAIN) { m = m->leftExpander.module; k++; }
		ConnectionSource* link = m && m->model == modelLink ? dynamic_cast<ConnectionSource*>(m) : nullptr;
		firstNumber = 5 + N * k;
		attached = link != nullptr;
		if (!link) { seenLink = nullptr; return; }
		const uint32_t v = link->cfgVersion.load();
		if (link == seenLink && v == seenLinkCfg) return;
		// never wait on the audio thread: a busy lock is tried again next time
		std::unique_lock<std::mutex> a(link->cfgMutex, std::try_to_lock);
		if (!a.owns_lock()) return;
		std::unique_lock<std::mutex> b(cmx, std::try_to_lock);
		if (!b.owns_lock()) return;
		conn = link->cfg;
		connVersion++;
		seenLink = link;
		seenLinkCfg = v;
	}

	void senderLoop() {
		UdpSender udp;
		Connection c;
		uint32_t seenConn = 0;
		std::string resolvedHost;
		int resolvedPort = -1;
		double lastResolve = -1e9, lastPing = -1e9;
		Sending ts;
		startSending(ts);
		std::vector<osc::Message> msgs, aux, in;
		std::vector<std::vector<uint8_t>> packets;
		std::vector<uint8_t> rx(4096);
		std::string fromIp, err;
		int32_t session = 0;
		bool wasAnswering = false;
		double next = nowSec();

		while (running) {
			const double now = nowSec();
			const bool att = attached.load();
			const uint32_t v = connVersion.load();
			if (v != seenConn) {
				std::lock_guard<std::mutex> lk(cmx);
				c = conn;
				seenConn = v;
			}
			syncAddresses(ts);
			if (att && (c.host != resolvedHost || c.port != resolvedPort || (!udp.ready() && now - lastResolve > 3.0))) {
				if (c.host != resolvedHost || c.port != resolvedPort) { session = 0; lastPong = -1e9; }
				resolvedHost = c.host;
				resolvedPort = c.port;
				lastResolve = now;
				err.clear();
				udp.setTarget(c.host, c.port, err);
			}
			const std::string targetIp = udp.targetIp();

			// answers
			for (int k = 0; k < 64; k++) {
				const int n = udp.receive(rx.data(), rx.size(), fromIp);
				if (n < 0) break;
				in.clear();
				if (!osc::parse(rx.data(), (size_t) n, in)) continue;
				for (const osc::Message& m : in) {
					if (m.address != "/rw/pong") { answerTargets(m); continue; }
					if (fromIp != targetIp) continue;
					lastPong = now;
					const int32_t s = (int32_t) m.number(3);
					if (session != 0 && s != session) resendRequest = true;   // restarted: send everything again
					session = s;
				}
			}
			const bool answering = att && now - lastPong.load() < ANSWER_TIMEOUT;
			if (answering && !wasAnswering) forgetAllDescribed(ts);
			wasAnswering = answering;
			if (resendRequest.exchange(false)) resendTargets(ts);
			if (!att && learningTarget() >= 0) cancelLearn();   // not next to Link: nowhere to learn from

			msgs.clear();
			aux.clear();
			const bool ok = att && udp.ready();
			collectTargets(ts, msgs, ok);
			if (ok && now - lastPing >= 1.0) { aux.push_back(osc::Message::integer("/rw/ping", 1)); lastPing = now; }
			askTargets(ts, aux, answering, now);
			if (ok && (!msgs.empty() || !aux.empty())) {
				packets.clear();
				osc::pack(msgs, MAX_PACKET, packets);
				osc::pack(aux, MAX_PACKET, packets);
				for (auto& p : packets)
					if (!udp.send(p.data(), p.size(), err)) break;
			}

			next += 1.0 / clamp(c.rate, 10, 250);
			double t = nowSec();
			if (next < t - 0.25) next = t;
			while (running && (t = nowSec()) < next) system::sleep(std::min(next - t, 0.005));
		}
		if (udp.ready()) stopSending(ts, udp);
	}
};

namespace {

// ---- layout (mm) ----
const float W = 14 * 5.08f;
const float COLS_Y = 12.4f;
const float ROW_TOP = 15.f, ROW_PITCH = 14.f, ROW_CENTER = 6.6f;
const float SCREEN_X = 3.f, SCREEN_W = 37.8f, SCREEN_H = 10.8f;
const float BASE_X = 46.3f, DEPTH_X = 55.6f, CV_X = 64.8f;
float rowY(int t) { return ROW_TOP + ROW_PITCH * t + ROW_CENTER; }

struct TargetsArt : Widget {
	Targets* module = nullptr;
	void draw(const DrawArgs& args) override {
		NVGcontext* vg = args.vg;
		auto f = font(FONT_SANS);
		if (!f) return;
		// header, as large as fits between the screws
		const char* a = "RASTER WEAVER";
		const char* b = "TARGETS";
		float sz = SZ_TITLE, sp = 0.4f;
		const float room = W - 2 * 11.f;
		auto width = [&]() { return textWidthMm(vg, f, a, sz, sp) + 1.6f + textWidthMm(vg, f, b, sz, sp); };
		while (sz > 2.4f && width() > room) { sz -= 0.1f; sp = std::max(0.2f, sp - 0.02f); }
		const float x0 = (W - width()) / 2;
		text(vg, f, x0, 6.5f, a, sz, C_SILK, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE, sp);
		text(vg, f, x0 + textWidthMm(vg, f, a, sz, sp) + 1.6f, 6.5f, b, sz, C_BRAND, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE, sp);

		if (module && !module->attached) {
			text(vg, f, W / 2, COLS_Y, "Place to the right of Raster Weaver Link", SZ_LABEL, C_ERR);
			return;
		}
		text(vg, f, BASE_X, COLS_Y, "BASE", SZ_SMALL, C_SILK_DIM);
		text(vg, f, DEPTH_X, COLS_Y, "DEPTH", SZ_SMALL, C_SILK_DIM);
		text(vg, f, CV_X, COLS_Y, "CV", SZ_SMALL, C_SILK_DIM);
		// faint rules between the rows
		for (int t = 1; t < N; t++) {
			const float y = ROW_TOP + ROW_PITCH * t;
			nvgBeginPath(vg);
			nvgMoveTo(vg, mm2px(SCREEN_X + SCREEN_W + 1.2f), mm2px(y));
			nvgLineTo(vg, mm2px(W - 2.f), mm2px(y));
			nvgStrokeColor(vg, nvgTransRGBA(C_SILK_DIM, 40));
			nvgStrokeWidth(vg, mm2px(0.25f));
			nvgStroke(vg);
		}
	}
};

}  // namespace

struct TargetsWidget : ModuleWidget {
	TargetsWidget(Targets* module) {
		setModule(module);
		setPanel(createPanel(asset::plugin(pluginInstance, "res/RasterWeaverTargets.svg")));
		addChild(createWidget<QuietScrew>(Vec(RACK_GRID_WIDTH, 0)));
		addChild(createWidget<QuietScrew>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
		TargetsArt* art = new TargetsArt;
		art->module = module;
		art->box.size = box.size;
		addChild(art);

		static const char* const names[3] = {"Feedback \xE2\x80\xBA Zoom", "Feedback \xE2\x80\xBA Rotate", "Noise \xE2\x80\xBA Detail"};
		static const char* const ranges[3] = {"0.95\xE2\x80\xA6" "1.10", "-45\xE2\x80\xA6" "45", "0.30"};
		for (int t = 0; t < N; t++) {
			const float y = rowY(t);
			TargetScreen* s = new TargetScreen;
			s->host = module;
			s->index = t;
			s->twoLines = true;
			if (t < 3) { s->previewName = names[t]; s->previewRange = ranges[t]; }
			s->box.pos = mm2px(Vec(SCREEN_X, y - SCREEN_H / 2));
			s->box.size = mm2px(Vec(SCREEN_W, SCREEN_H));
			addChild(s);
			addParam(createParamCentered<TargetKnob>(mm2px(Vec(BASE_X, y)), module, Targets::BASE_PARAM + t));
			addParam(createParamCentered<Trimpot>(mm2px(Vec(DEPTH_X, y)), module, Targets::DEPTH_PARAM + t));
			addInput(createInputCentered<TargetPort>(mm2px(Vec(CV_X, y)), module, Targets::CV_INPUT + t));
		}
	}

	void appendContextMenu(ui::Menu* menu) override {
		Targets* m = dynamic_cast<Targets*>(module);
		if (!m) return;
		menu->addChild(new ui::MenuSeparator);
		if (!m->attached) menu->addChild(createMenuLabel("Not sending: place it to the right of Raster Weaver Link."));
		else {
			Connection c;
			{
				std::lock_guard<std::mutex> lk(m->cmx);
				c = m->conn;
			}
			menu->addChild(createMenuLabel(string::f("Sends to %s:%d (Send to on Raster Weaver Link)", c.host.c_str(), c.port)));
		}
		menu->addChild(new ui::MenuSeparator);
		appendTargetList(menu, m);
		menu->addChild(createMenuItem("Add 8 more targets", "another Targets module, to the right", [=]() { addTargetsModule(this); }));
	}
};

Model* modelTargets = createModel<Targets, TargetsWidget>("RasterWeaverTargets");

namespace rwl {

void addTargetsModule(ModuleWidget* from) {
	// the right end of the chain
	ModuleWidget* end = from;
	for (int k = 0; k < MAX_CHAIN; k++) {
		Module* r = end->module ? end->module->rightExpander.module : nullptr;
		if (!r || r->model != modelTargets) break;
		ModuleWidget* w = APP->scene->rack->getModule(r->id);
		if (!w) break;
		end = w;
	}
	Module* m = modelTargets->createModule();
	APP->engine->addModule(m);
	ModuleWidget* w = modelTargets->createModuleWidget(m);
	APP->scene->rack->addModule(w);
	APP->scene->rack->setModulePosForce(w, end->box.pos.plus(Vec(end->box.size.x, 0)));
	history::ModuleAdd* h = new history::ModuleAdd;
	h->name = "add Raster Weaver Targets";
	h->setModule(w);
	APP->history->push(h);
}

}  // namespace rwl
