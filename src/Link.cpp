// Raster Weaver Link: drives Raster Weaver from a Rack patch over OSC.
//
// Control scheme: every input on the panel sends. Macros 1–8 and the crossfader go to Raster Weaver's fixed
// addresses; the four targets go to any control (learned by touching it in Raster Weaver, or pasted from its
// "Copy OSC address"); the stage section sends GO, cues, patch states, pause, the clock's tempo and the
// downbeat. The audio section only produces CV (envelopes and a beat trigger): patch it into a macro, a
// target or GO, so every route is a visible cable. Raster Weaver Targets modules placed to the right add
// eight targets each (Targets.cpp).
//
// The link is two-way. Raster Weaver (0.9.21 and later) answers on the same port: /rw/ping → /rw/pong says
// it is there (and whether it was restarted, so the values are sent again); /rw/describe gives a control's
// name and values in its own units; /rw/learn → /rw/learned gives the address of the control touched there.
//
// Threads:
//   - audio thread (process): reads knobs, CV and audio, writes the latest value of every outgoing control
//     into an atomic slot and counts trigger events. No locks, no allocation, no network.
//   - sender thread (one per module): at the send rate compares each slot with what it last sent, packs the
//     changes and pending events into OSC bundles, sends them over UDP and reads the answers.
//   - UI thread: menus and screens; shares the configuration and what Raster Weaver said under mutexes.
#include "targets.hpp"

#include <algorithm>
#include <cmath>
#include <pthread.h>   // not std::thread: see nowSec()

using namespace rwl;

namespace {

// ---- what is sent -----------------------------------------------------------------------------------
const int NUM_MACROS = 8, NUM_TARGETS = 4;
const int RATES[] = {30, 60, 120};
const int PPQNS[] = {1, 2, 4, 8, 12, 24, 48, 96};
const int AUTO_PPQNS[] = {1, 2, 4, 8, 24, 48, 96};   // what "auto" chooses from (the common clock rates)
const int BEAT_DIVS[] = {1, 2, 4, 8, 16};

enum Slot { S_MACRO, S_XFADE = S_MACRO + NUM_MACROS, S_STATE, S_PAUSE, S_BPM, NUM_SLOTS };
enum Event { E_GO, E_NEXT, E_PREV, E_DOWNBEAT, NUM_EVENTS };
// CV inputs with a voltage range (besides the targets): macros, crossfader
enum Ranged { R_MACRO, R_XFADE = R_MACRO + NUM_MACROS, NUM_RANGED };

const float BPM_EPS = 0.05f;
const double MONITOR_HOLD = 3.0;   // seconds a sent address stays on the display
const float PI = 3.14159265f;

struct MonitorEntry {
	std::string address, value;
	double time = 0.0;
};

// What Raster Weaver said, for the screens and menus.
struct Remote {
	double since = 0.0;            // when the current host and port were set
	double lastPong = -1e9;
	std::string version, computer;
	double restarted = -1e9;       // when a restart was noticed (and everything was sent again)
	std::string macroName[NUM_MACROS];
	struct Found {
		std::string ip, computer, version;
		double time = 0.0;
	};
	std::vector<Found> found;      // Raster Weavers that answered a search of the network (not this computer's)
	Found local;                   // this computer's Raster Weaver, when it answered on 127.0.0.1
	bool answering(double now) const { return now - lastPong < ANSWER_TIMEOUT; }
};

// Envelope follower with a band split (whole signal, bass below ~150 Hz, treble above ~3 kHz) and a beat
// detector on the bass: a fast envelope jumping well above its own slow average.
struct AudioAnalyzer {
	float lowA = 0.f, lowB = 0.f, hiA = 0.f, hiB = 0.f;
	float env[3] = {};
	float fast = 0.f, slow = 0.f, sinceBeat = 1.f;
	bool armed = true;
	// returns true on a beat
	bool process(float x, float dt, float cLow, float cHigh, float atk, float rel, float gain) {
		lowA += cLow * (x - lowA);
		lowB += cLow * (lowA - lowB);
		hiA += cHigh * (x - hiA);
		float h1 = x - hiA;
		hiB += cHigh * (h1 - hiB);
		float high = h1 - hiB;
		// ±5 V audio ≈ 1.0; the bands get some make-up gain since they carry less energy
		const float r[3] = {std::fabs(x), std::fabs(lowB) * 1.5f, std::fabs(high) * 3.f};
		for (int k = 0; k < 3; k++) {
			float t = r[k] * gain * 0.2f;
			env[k] += (t > env[k] ? atk : rel) * (t - env[k]);
		}
		const float b = r[1] * gain * 0.2f;
		fast += (b > fast ? 0.02f : 0.0015f) * (b - fast) * (dt * 44100.f);
		slow += 0.00008f * (fast - slow) * (dt * 44100.f);
		sinceBeat += dt;
		if (armed && fast > slow * 1.6f + 0.14f && sinceBeat > 0.12f) {
			armed = false;
			sinceBeat = 0.f;
			return true;
		}
		if (!armed && fast < slow * 1.2f + 0.03f) armed = true;
		return false;
	}
};

// the clock rate "auto" assumes: the smallest common one that puts the tempo at 200 BPM or below
int autoPpqn(float pulsesPerMinute) {
	for (int p : AUTO_PPQNS) if (pulsesPerMinute / p <= 200.5f) return p;
	return 96;
}

}  // namespace

struct Link : Module, TargetHost, ConnectionSource {
	enum ParamId {
		ENUMS(MACRO_PARAM, NUM_MACROS),
		XFADE_PARAM,
		GO_PARAM,
		PAUSE_PARAM,
		PREV_PARAM,
		NEXT_PARAM,
		STATE_PARAM,
		RESEND_PARAM,
		ENUMS(BASE_PARAM, NUM_TARGETS),
		ENUMS(DEPTH_PARAM, NUM_TARGETS),
		GAIN_PARAM,
		DECAY_PARAM,
		PARAMS_LEN
	};
	enum InputId {
		ENUMS(MACRO_INPUT, NUM_MACROS),
		XFADE_INPUT,
		GO_INPUT,
		PAUSE_INPUT,
		PREV_INPUT,
		NEXT_INPUT,
		STATE_INPUT,
		CLOCK_INPUT,
		ENUMS(TARGET_INPUT, NUM_TARGETS),
		AUDIO_INPUT,
		RESET_INPUT,
		INPUTS_LEN
	};
	enum OutputId { LEVEL_OUTPUT, BASS_OUTPUT, TREBLE_OUTPUT, BEAT_OUTPUT, OUTPUTS_LEN };
	enum LightId { ENUMS(MACRO_LIGHT, NUM_MACROS), XFADE_LIGHT, GO_LIGHT, PAUSE_LIGHT, BEAT_LIGHT, LIGHTS_LEN };

	// ---- shared with the sender thread ----
	struct AtomicSlot {
		std::atomic<float> v{0.f};
		std::atomic<bool> live{false};   // the control has changed since the patch loaded: it may send
	};
	AtomicSlot slots[NUM_SLOTS];
	std::atomic<uint32_t> stageEvents[NUM_EVENTS];
	std::atomic<int> rangeMode[NUM_RANGED];
	std::atomic<bool> rangeBipolar[NUM_RANGED];
	std::atomic<int> ppqn{0};          // 0: auto
	std::atomic<int> detectedPpqn{0};  // what auto chose (0: no clock yet)
	std::atomic<int> beatDiv{1};
	std::atomic<bool> resendRequest{false};
	std::atomic<bool> clockActive{false};
	std::atomic<double> scanUntil{0.0};   // search the network for Raster Weaver until then

	std::mutex monMutex;                 // guards everything below
	std::vector<MonitorEntry> monitor;   // in order of first appearance
	std::string netError;
	float msgsPerSec = 0.f;
	double lastSend = -1e9;
	Remote remote;

	pthread_t sender;
	bool senderStarted = false;
	std::atomic<bool> running{true};

	// ---- audio thread only ----
	dsp::ClockDivider controlDiv, lightDiv;
	dsp::SchmittTrigger goTrig, prevTrig, nextTrig, clockTrig, resetTrig;
	dsp::BooleanTrigger goButton, prevButton, nextButton, resendButton;
	dsp::PulseGenerator goPulse, beatPulse, beatLightPulse, kickLightPulse;
	AudioAnalyzer audio;
	float slotBaseline[NUM_SLOTS] = {};
	bool baselined = false;
	bool autoBipolar[NUM_RANGED] = {};
	float cLow = 0.f, cHigh = 0.f, atk = 0.f, rel = 0.f, gain = 1.f;
	int64_t clockSamples = 0, beatSamples = 0;
	int clockEdges = 0, autoP = 0, beatCount = 0;
	bool clockLocked = false;

	Link();
	~Link() override {
		running = false;   // the sender sleeps at most 5 ms at a time
		if (senderStarted) pthread_join(sender, nullptr);
	}

	Remote getRemote() {
		std::lock_guard<std::mutex> lk(monMutex);
		return remote;
	}
	bool isAnswering() override {
		std::lock_guard<std::mutex> lk(monMutex);
		return remote.answering(nowSec());
	}

	void onReset() override {
		resetTargets();
		for (auto& r : rangeMode) r = RANGE_AUTO;
		ppqn = 0;
		beatDiv = 1;
	}

	json_t* dataToJson() override {
		Connection c = getConfig();
		json_t* root = json_object();
		json_object_set_new(root, "host", json_string(c.host.c_str()));
		json_object_set_new(root, "port", json_integer(c.port));
		json_object_set_new(root, "rate", json_integer(c.rate));
		json_object_set_new(root, "ppqn", json_integer(ppqn));
		json_object_set_new(root, "beatDiv", json_integer(beatDiv));
		json_object_set_new(root, "targets", targetsToJson());
		json_t* rs = json_array();
		for (auto& r : rangeMode) json_array_append_new(rs, json_integer(r));
		json_object_set_new(root, "ranges", rs);
		return root;
	}

	void dataFromJson(json_t* root) override {
		if (json_t* p = json_object_get(root, "ppqn")) ppqn = std::max(0, (int) json_integer_value(p));
		if (json_t* p = json_object_get(root, "beatDiv")) beatDiv = clamp((int) json_integer_value(p), 1, 16);
		json_t* rs = json_object_get(root, "ranges");
		for (int r = 0; r < NUM_RANGED; r++) rangeMode[r] = clamp((int) json_integer_value(json_array_get(rs, r)), 0, 2);
		targetsFromJson(json_object_get(root, "targets"), rs, NUM_RANGED);
		editConfig([&](Connection& c) {
			json_t* h = json_object_get(root, "host");
			c.host = json_is_string(h) ? json_string_value(h) : "127.0.0.1";
			if (json_t* p = json_object_get(root, "port")) c.port = (int) json_integer_value(p);
			if (json_t* p = json_object_get(root, "rate")) c.rate = (int) json_integer_value(p);
		});
	}

	// ---- audio thread ----
	void setSlot(int i, float v) {
		slots[i].v.store(v, std::memory_order_relaxed);
		if (!baselined) slotBaseline[i] = v;
		else if (!slots[i].live.load(std::memory_order_relaxed) && std::fabs(v - slotBaseline[i]) > 1e-4f) slots[i].live.store(true, std::memory_order_relaxed);
	}
	void fire(int e) { stageEvents[e].fetch_add(1, std::memory_order_relaxed); }

	// Whether a macro / crossfader CV is read as bipolar (−5 to 5 V). Auto switches to bipolar the first time
	// the cable goes below −0.2 V and back when it is unplugged.
	bool bipolar(int r, Input& in) {
		const int mode = rangeMode[r].load(std::memory_order_relaxed);
		if (!in.isConnected()) autoBipolar[r] = false;
		else if (mode == RANGE_AUTO && in.getVoltage() < -0.2f) autoBipolar[r] = true;
		const bool b = mode == RANGE_BI || (mode == RANGE_AUTO && autoBipolar[r]);
		rangeBipolar[r].store(b, std::memory_order_relaxed);
		return b;
	}
	// macros and crossfader: the knob plus the CV; 0–10 V adds 0–1, −5–5 V covers 0–1 from the knob up
	float knobPlusCv(int r, int param, int input) {
		Input& in = inputs[input];
		const bool b = bipolar(r, in);
		const float cv = in.isConnected() ? (b ? in.getVoltage() + 5.f : in.getVoltage()) * 0.1f : 0.f;
		return clamp(params[param].getValue() + cv, 0.f, 1.f);
	}

	void process(const ProcessArgs& args) override {
		// triggers, every sample (short pulses must not be missed)
		if (goTrig.process(inputs[GO_INPUT].getVoltage(), 0.1f, 1.f)) { fire(E_GO); goPulse.trigger(0.15f); }
		if (prevTrig.process(inputs[PREV_INPUT].getVoltage(), 0.1f, 1.f)) fire(E_PREV);
		if (nextTrig.process(inputs[NEXT_INPUT].getVoltage(), 0.1f, 1.f)) fire(E_NEXT);
		if (resetTrig.process(inputs[RESET_INPUT].getVoltage(), 0.1f, 1.f)) { fire(E_DOWNBEAT); beatCount = 0; }
		processTargetTriggers();
		processClock(args);

		// audio → envelopes and beat (every kick lights the light dimly; the kicks BEAT fires on light it fully)
		Input& in = inputs[AUDIO_INPUT];
		if (audio.process(in.isConnected() ? in.getVoltageSum() : 0.f, args.sampleTime, cLow, cHigh, atk, rel, gain)) {
			kickLightPulse.trigger(0.08f);
			if (++beatCount >= beatDiv.load(std::memory_order_relaxed)) {
				beatCount = 0;
				beatPulse.trigger(5e-3f);
				beatLightPulse.trigger(0.12f);
			}
		}
		for (int k = 0; k < 3; k++) outputs[LEVEL_OUTPUT + k].setVoltage(10.f * clamp(audio.env[k], 0.f, 1.f));
		outputs[BEAT_OUTPUT].setVoltage(beatPulse.process(args.sampleTime) ? 10.f : 0.f);

		if (controlDiv.process()) controlTick(args.sampleRate);
		if (lightDiv.process()) lightTick(args.sampleTime * lightDiv.getDivision());
	}

	// Tempo from the clock: measured over one beat (ppqn pulses). Auto takes the clock rate from the first two
	// pulses and keeps it while the clock runs (so a tempo change isn't read as a rate change).
	void processClock(const ProcessArgs& args) {
		clockSamples++;
		beatSamples++;
		if (clockTrig.process(inputs[CLOCK_INPUT].getVoltage(), 0.1f, 1.f)) {
			const int64_t interval = clockSamples;
			clockSamples = 0;
			if (!clockLocked) {
				clockLocked = true;
				clockEdges = 0;
				beatSamples = 0;
				autoP = 0;
				return;
			}
			int p = ppqn.load(std::memory_order_relaxed);
			if (p == 0) {
				if (autoP == 0) {
					autoP = autoPpqn(60.f / (interval * args.sampleTime));
					detectedPpqn = autoP;
					const float bpm = 60.f / (interval * args.sampleTime * autoP);
					if (bpm >= 1.f && bpm <= 999.f) { setSlot(S_BPM, std::round(bpm * 10.f) / 10.f); clockActive = true; }
					clockEdges = 0;
					beatSamples = 0;
					return;
				}
				p = autoP;
			}
			if (++clockEdges >= p) {
				const float bpm = 60.f / (beatSamples * args.sampleTime);
				if (bpm >= 1.f && bpm <= 999.f) { setSlot(S_BPM, std::round(bpm * 10.f) / 10.f); clockActive = true; }
				clockEdges = 0;
				beatSamples = 0;
			}
		}
		if (clockLocked && clockSamples * args.sampleTime > 4.f) {
			clockLocked = false;
			clockActive = false;
			autoP = 0;
			detectedPpqn = 0;
		}
	}

	void controlTick(float sr) {
		for (int i = 0; i < NUM_MACROS; i++) setSlot(S_MACRO + i, knobPlusCv(R_MACRO + i, MACRO_PARAM + i, MACRO_INPUT + i));
		setSlot(S_XFADE, knobPlusCv(R_XFADE, XFADE_PARAM, XFADE_INPUT));
		setSlot(S_STATE, (float) clamp((int) std::round(params[STATE_PARAM].getValue() + inputs[STATE_INPUT].getVoltage()), 1, 8));
		setSlot(S_PAUSE, (params[PAUSE_PARAM].getValue() > 0.5f || inputs[PAUSE_INPUT].getVoltage() >= 1.f) ? 1.f : 0.f);
		if (!baselined) setSlot(S_BPM, 0.f);
		controlTargets();
		baselined = true;

		if (goButton.process(params[GO_PARAM].getValue() > 0.f)) { fire(E_GO); goPulse.trigger(0.15f); }
		if (prevButton.process(params[PREV_PARAM].getValue() > 0.f)) fire(E_PREV);
		if (nextButton.process(params[NEXT_PARAM].getValue() > 0.f)) fire(E_NEXT);
		if (resendButton.process(params[RESEND_PARAM].getValue() > 0.f)) resendRequest = true;

		cLow = 1.f - std::exp(-2.f * PI * 150.f / sr);
		cHigh = 1.f - std::exp(-2.f * PI * 3000.f / sr);
		atk = 1.f - std::exp(-1.f / (0.003f * sr));
		rel = 1.f - std::exp(-1.f / (0.02f * std::pow(75.f, params[DECAY_PARAM].getValue()) * sr));
		gain = params[GAIN_PARAM].getValue();
	}

	void lightTick(float dt) {
		for (int i = 0; i < NUM_MACROS; i++) lights[MACRO_LIGHT + i].setBrightness(slots[S_MACRO + i].v.load(std::memory_order_relaxed));
		lights[XFADE_LIGHT].setBrightness(slots[S_XFADE].v.load(std::memory_order_relaxed));
		lights[GO_LIGHT].setBrightnessSmooth(goPulse.process(dt) ? 1.f : 0.f, dt);
		lights[PAUSE_LIGHT].setBrightness(slots[S_PAUSE].v.load(std::memory_order_relaxed));
		const bool out = beatLightPulse.process(dt), kick = kickLightPulse.process(dt);
		lights[BEAT_LIGHT].setBrightnessSmooth(out ? 1.f : kick ? 0.3f : 0.f, dt, 30.f);
	}

	// ---- sender thread ----
	void senderLoop();
	void handleAnswer(const osc::Message& m, const std::string& fromIp, const std::string& targetIp, double now, int32_t& session);
};

namespace {

// Macros say what they do in Raster Weaver's terms once it has answered.
struct MacroQuantity : ParamQuantity {
	std::string getLabel() override {
		Link* m = dynamic_cast<Link*>(module);
		const int i = paramId - Link::MACRO_PARAM;
		std::string n = m ? m->getRemote().macroName[i] : "";
		return string::f("Macro %d", i + 1) + (n.empty() || n == string::f("Macro %d", i + 1) ? "" : ": " + n);
	}
};

// Macro and crossfader CV inputs say how they read the cable.
struct RangedInfo : PortInfo {
	int range = 0;
	std::string getDescription() override {
		Link* m = dynamic_cast<Link*>(module);
		if (!m) return "";
		const int mode = m->rangeMode[range].load();
		const bool b = m->rangeBipolar[range].load();
		std::string how = b ? "\xE2\x88\x92" "5 to 5 V covers 0 to 1, from the knob up." : "0 to 10 V adds 0 to 1 to the knob.";
		std::string modeText = mode != RANGE_AUTO ? "Range: " + RANGE_LABELS[mode] + "."
			: b ? "Range: auto, reading \xE2\x88\x92" "5 to 5 V (the cable went negative)."
			: "Range: auto, reading 0 to 10 V (\xE2\x88\x92" "5 to 5 V once the cable goes negative).";
		return how + " Values stop at 0 and 1.\n" + modeText + " Right-click to change.";
	}
};

}  // namespace

Link::Link() {
	config(PARAMS_LEN, INPUTS_LEN, OUTPUTS_LEN, LIGHTS_LEN);
	for (int i = 0; i < NUM_MACROS; i++) {
		configParam<MacroQuantity>(MACRO_PARAM + i, 0.f, 1.f, 0.f, string::f("Macro %d", i + 1));
		configInput<RangedInfo>(MACRO_INPUT + i, string::f("Macro %d CV", i + 1))->range = R_MACRO + i;
		configLight(MACRO_LIGHT + i, string::f("Macro %d value sent", i + 1));
	}
	configParam(XFADE_PARAM, 0.f, 1.f, 0.f, "A/B crossfader");
	configInput<RangedInfo>(XFADE_INPUT, "Crossfader CV")->range = R_XFADE;
	configLight(XFADE_LIGHT, "Crossfader value sent");
	configButton(GO_PARAM, "GO: next scene or patch state");
	configInput(GO_INPUT, "GO trigger");
	configSwitch(PAUSE_PARAM, 0.f, 1.f, 0.f, "Pause Raster Weaver", {"Running", "Paused"});
	configInput(PAUSE_INPUT, "Pause gate (high = paused)");
	configButton(PREV_PARAM, "Previous cue");
	configInput(PREV_INPUT, "Previous cue trigger");
	configButton(NEXT_PARAM, "Next cue");
	configInput(NEXT_INPUT, "Next cue trigger");
	configParam(STATE_PARAM, 1.f, 8.f, 1.f, "Patch state")->snapEnabled = true;
	configInput(STATE_INPUT, "Patch state CV (1 V per state, added to the knob)");
	configInput(CLOCK_INPUT, "Clock: sets Raster Weaver's tempo (pulses per beat are detected; right-click the module to set them)");
	configInput(RESET_INPUT, "Reset: the next beat in Raster Weaver is beat 1");
	configButton(RESEND_PARAM, "Send all values again (happens by itself when Raster Weaver restarts)");
	configTargets(this, NUM_TARGETS, BASE_PARAM, DEPTH_PARAM, TARGET_INPUT);
	for (int r = 0; r < NUM_RANGED; r++) { rangeMode[r] = RANGE_AUTO; rangeBipolar[r] = false; }
	configParam(GAIN_PARAM, 0.f, 4.f, 1.f, "Audio gain", "%", 0.f, 100.f);
	configParam(DECAY_PARAM, 0.f, 1.f, 0.4f, "Envelope decay", " ms", 75.f, 20.f);
	configInput(AUDIO_INPUT, "Audio (polyphonic cables are summed)");
	configOutput(LEVEL_OUTPUT, "Level envelope (0–10 V)");
	configOutput(BASS_OUTPUT, "Bass envelope (0–10 V)");
	configOutput(TREBLE_OUTPUT, "Treble envelope (0–10 V)");
	configOutput(BEAT_OUTPUT, "Beat trigger (on bass hits; right-click to fire on every 2nd, 4th… kick)");
	configLight(BEAT_LIGHT, "Beat (dim: a kick, bright: BEAT fires)");
	for (auto& e : stageEvents) e = 0;
	controlDiv.setDivision(32);
	lightDiv.setDivision(256);
	{
		std::lock_guard<std::mutex> lk(monMutex);
		remote.since = nowSec();
	}
	senderStarted = pthread_create(&sender, nullptr, [](void* self) -> void* { static_cast<Link*>(self)->senderLoop(); return nullptr; }, this) == 0;
}

// An answer from Raster Weaver (sender thread). session: the last session number seen from the target.
void Link::handleAnswer(const osc::Message& m, const std::string& fromIp, const std::string& targetIp, double now, int32_t& session) {
	if (m.address == "/rw/pong") {
		const std::string version = m.text(1), computer = m.text(2);
		const int32_t s = (int32_t) m.number(3);
		bool restarted = false;
		{
			std::lock_guard<std::mutex> lk(monMutex);
			if (fromIp.compare(0, 4, "127.") == 0) {
				remote.local.ip = fromIp; remote.local.computer = computer; remote.local.version = version; remote.local.time = now;
			}
			else {
				auto it = std::find_if(remote.found.begin(), remote.found.end(), [&](const Remote::Found& f) { return f.ip == fromIp; });
				if (it == remote.found.end() && remote.found.size() < 16) { remote.found.push_back(Remote::Found()); it = remote.found.end() - 1; }
				if (it != remote.found.end()) { it->ip = fromIp; it->computer = computer; it->version = version; it->time = now; }
			}
			if (fromIp == targetIp) {
				remote.lastPong = now;
				remote.version = version;
				remote.computer = computer;
				if (session != 0 && s != session) { restarted = true; remote.restarted = now; }
			}
		}
		if (fromIp == targetIp) {
			if (restarted) resendRequest = true;   // a restarted Raster Weaver gets everything again
			session = s;
		}
		return;
	}
	answerTargets(m);
	if (m.address == "/rw/described") {
		const std::string a = m.text(0);
		if (a.size() == 11 && a.compare(0, 10, "/rw/macro/") == 0 && a[10] >= '1' && a[10] <= '8') {
			std::lock_guard<std::mutex> lk(monMutex);
			remote.macroName[a[10] - '1'] = m.number(1) != 0.f ? m.text(2) : "";
		}
	}
}

void Link::senderLoop() {
	UdpSender udp;
	Connection c;
	uint32_t seenCfg = 0;
	std::string resolvedHost;
	int resolvedPort = -1;
	double lastResolve = -1e9;
	float last[NUM_SLOTS];
	for (float& x : last) x = NAN;
	uint32_t seenEv[NUM_EVENTS];
	for (int e = 0; e < NUM_EVENTS; e++) seenEv[e] = stageEvents[e].load();
	Sending ts;
	startSending(ts);
	std::vector<osc::Message> msgs, aux, in;
	std::vector<std::vector<uint8_t>> packets;
	double windowStart = nowSec();
	int windowMsgs = 0;
	std::string resolveError, sendError;
	char buf[64];
	double next = nowSec();
	// the conversation with Raster Weaver
	int32_t session = 0;
	bool wasAnswering = false;
	double lastPing = -1e9, lastScan = -1e9, lastMacroDescribe = -1e9;
	std::vector<uint8_t> rx(4096);
	std::string fromIp;

	while (running) {
		const double now = nowSec();

		// configuration
		uint32_t v = cfgVersion.load();
		if (v != seenCfg) {
			c = getConfig();
			seenCfg = v;
		}
		syncAddresses(ts);
		if (c.host != resolvedHost || c.port != resolvedPort || (!udp.ready() && now - lastResolve > 3.0)) {
			if (c.host != resolvedHost || c.port != resolvedPort) {   // somewhere else: start over
				session = 0;
				std::lock_guard<std::mutex> lk(monMutex);
				remote.lastPong = -1e9;
				remote.since = now;
				remote.version.clear();
				remote.computer.clear();
			}
			resolvedHost = c.host;
			resolvedPort = c.port;
			lastResolve = now;
			resolveError.clear();
			udp.setTarget(c.host, c.port, resolveError);
		}
		const std::string targetIp = udp.targetIp();

		// answers
		for (int k = 0; k < 64; k++) {
			const int n = udp.receive(rx.data(), rx.size(), fromIp);
			if (n < 0) break;
			in.clear();
			if (!osc::parse(rx.data(), (size_t) n, in)) continue;
			for (const osc::Message& m : in) handleAnswer(m, fromIp, targetIp, now, session);
		}
		bool answering;
		{
			std::lock_guard<std::mutex> lk(monMutex);
			answering = remote.answering(now);
		}
		if (answering && !wasAnswering) {   // (again) answering: ask for every name now
			lastMacroDescribe = -1e9;
			forgetAllDescribed(ts);
		}
		wasAnswering = answering;

		if (resendRequest.exchange(false)) {
			for (int i = 0; i < NUM_MACROS; i++) slots[S_MACRO + i].live = true;
			slots[S_XFADE].live = true;
			for (int i = 0; i < NUM_SLOTS; i++) if (i != S_STATE) last[i] = NAN;   // a state recall is an action, not a value
			resendTargets(ts);
		}

		msgs.clear();
		aux.clear();
		const bool ok = udp.ready();
		// events (always consumed, so nothing bursts out later)
		for (int e = 0; e < NUM_EVENTS; e++) {
			uint32_t n = stageEvents[e].load(std::memory_order_relaxed);
			uint32_t d = std::min<uint32_t>(n - seenEv[e], 4);
			seenEv[e] = n;
			for (uint32_t k = 0; ok && k < d; k++) {
				if (e == E_GO) msgs.push_back(osc::Message::bang("/rw/go"));
				else if (e == E_NEXT) msgs.push_back(osc::Message::bang("/rw/cue/next"));
				else if (e == E_PREV) msgs.push_back(osc::Message::bang("/rw/cue/prev"));
				else if (e == E_DOWNBEAT && k == 0) msgs.push_back(osc::Message::bang("/rw/downbeat"));
			}
		}
		// values that changed
		for (int i = 0; ok && i < NUM_SLOTS; i++) {
			if (!slots[i].live.load(std::memory_order_relaxed)) continue;
			const float x = slots[i].v.load(std::memory_order_relaxed);
			const bool fresh = std::isnan(last[i]);
			auto changed = [&](float eps) { return fresh || std::fabs(x - last[i]) >= eps; };
			if (i < S_XFADE) {
				if (changed(EPS)) { snprintf(buf, sizeof(buf), "/rw/macro/%d", i - S_MACRO + 1); msgs.push_back(osc::Message::flt(buf, x)); last[i] = x; }
			}
			else if (i == S_XFADE) { if (changed(EPS)) { msgs.push_back(osc::Message::flt("/rw/xfade", x)); last[i] = x; } }
			else if (i == S_STATE) { if (changed(0.5f)) { msgs.push_back(osc::Message::integer("/rw/state", (int) x)); last[i] = x; } }
			else if (i == S_PAUSE) { if (changed(0.5f)) { msgs.push_back(osc::Message::integer("/rw/pause", (int) x)); last[i] = x; } }
			else if (i == S_BPM) { if (x > 0.f && changed(BPM_EPS)) { msgs.push_back(osc::Message::flt("/rw/bpm", x)); last[i] = x; } }
		}
		collectTargets(ts, msgs, ok);

		// questions to Raster Weaver: is it there (every second), the names and units of what is sent, learn
		if (ok && now - lastPing >= 1.0) { aux.push_back(osc::Message::integer("/rw/ping", 1)); lastPing = now; }
		askTargets(ts, aux, answering, now);
		if (answering && now - lastMacroDescribe >= 2.0) {
			for (int i = 0; i < NUM_MACROS; i++) {
				snprintf(buf, sizeof(buf), "/rw/macro/%d", i + 1);
				aux.push_back(osc::Message().add(osc::Value::str(buf)));
				aux.back().address = "/rw/describe";
			}
			lastMacroDescribe = now;
		}

		// send: the control messages first, then the questions
		sendError.clear();
		if (!msgs.empty() || !aux.empty()) {
			packets.clear();
			osc::pack(msgs, MAX_PACKET, packets);
			osc::pack(aux, MAX_PACKET, packets);
			for (auto& p : packets)
				if (!udp.send(p.data(), p.size(), sendError)) break;
			windowMsgs += (int) msgs.size();
		}
		// a search of the network, for the Send to menu: every Raster Weaver answers. Twice a second while the
		// menu is open, every 5 s while the one set here isn't answering.
		if ((now < scanUntil.load() && now - lastScan >= 0.5) || (!answering && now - lastScan >= 5.0)) {
			std::vector<uint8_t> p;
			osc::encode(p, osc::Message::integer("/rw/ping", 2));
			udp.broadcast(c.port, p.data(), p.size());
			udp.sendTo("127.0.0.1", c.port, p.data(), p.size());
			lastScan = now;
		}

		// what the display shows
		{
			std::lock_guard<std::mutex> ml(monMutex);
			for (const osc::Message& m : msgs) {
				std::string val = m.args.empty() ? std::string("trigger") : m.args[0].type == 'f' ? string::f("%.3f", m.args[0].f) : string::f("%d", m.args[0].i);
				auto it = std::find_if(monitor.begin(), monitor.end(), [&](const MonitorEntry& x) { return x.address == m.address; });
				if (it != monitor.end()) { it->value = val; it->time = now; }
				else { MonitorEntry n; n.address = m.address; n.value = val; n.time = now; monitor.push_back(n); }
			}
			monitor.erase(std::remove_if(monitor.begin(), monitor.end(), [&](const MonitorEntry& x) { return now - x.time > MONITOR_HOLD; }), monitor.end());
			if (now - windowStart >= 1.0) { msgsPerSec = windowMsgs / float(now - windowStart); windowStart = now; windowMsgs = 0; }
			if (!msgs.empty() && sendError.empty()) lastSend = now;
			netError = !resolveError.empty() ? resolveError : sendError;
		}

		// absolute schedule: a tick that wakes late (Windows sleeps in ~16 ms steps) is made up by the next
		// one, so the average rate holds; only a long stall resets it
		next += 1.0 / clamp(c.rate, 10, 250);
		double t = nowSec();
		if (next < t - 0.25) next = t;
		while (running && (t = nowSec()) < next) system::sleep(std::min(next - t, 0.005));
	}
	stopSending(ts, udp);
}

// ---- widgets --------------------------------------------------------------------------------------------

namespace {

// ---- layout (mm) ----
const float W = 32 * 5.08f;
const float DISPLAY_Y = 10.5f, DISPLAY_H = 21.5f;
const float MACRO_HEAD = 35.f, MACRO_NUM = 39.7f, MACRO_KNOB = 45.6f, MACRO_JACK = 55.f;
float macroX(int i) { return 12.f + 13.8f * i; }
const float XFADE_X = 130.f;
const float STAGE_HEAD = 62.f, STAGE_LABEL = 66.4f, STAGE_CTRL = 71.9f, STAGE_JACK = 81.2f;
const float GO_X = 12.f, PAUSE_X = 26.f, PREV_X = 42.f, NEXT_X = 55.f, STATE_X = 71.f, CLOCK_X = 101.f, RESET_X = 125.f, RESEND_X = 148.f;
const float LOWER_HEAD = 88.3f;
const float TARGET_X[2] = {5.f, 54.5f}, TARGET_Y[2] = {91.f, 109.f}, TARGET_W = 46.5f, TARGET_SCREEN_H = 6.3f;
const float T_LABEL = 7.9f, T_CTRL = 13.1f;                 // below the block's top
const float T_BASE = 8.f, T_DEPTH = 22.5f, T_CV = 37.f;     // from the block's left
float targetBX(int t) { return TARGET_X[t % 2]; }
float targetBY(int t) { return TARGET_Y[t / 2]; }
const float AUDIO_COL[4] = {113.f, 126.f, 139.f, 151.5f};
const float AUDIO_ROW1_LABEL = TARGET_Y[0] + T_LABEL, AUDIO_ROW1 = TARGET_Y[0] + T_CTRL;
const float AUDIO_ROW2_LABEL = TARGET_Y[1] + T_LABEL + 0.6f, AUDIO_ROW2 = TARGET_Y[1] + T_CTRL;

void section(NVGcontext* vg, std::shared_ptr<window::Font> f, float x0, float x1, float y, const char* title) {
	const float sp = 0.3f;
	text(vg, f, x0, y, title, SZ_SECTION, C_SILK, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE, sp);
	float tw = textWidthMm(vg, f, title, SZ_SECTION, sp);
	nvgBeginPath(vg);
	nvgMoveTo(vg, mm2px(x0 + tw + 1.8f), mm2px(y));
	nvgLineTo(vg, mm2px(x1), mm2px(y));
	nvgStrokeColor(vg, nvgTransRGBA(C_SILK_DIM, 110));
	nvgStrokeWidth(vg, mm2px(0.3f));
	nvgStroke(vg);
}
void vline(NVGcontext* vg, float x, float y0, float y1) {
	nvgBeginPath(vg);
	nvgMoveTo(vg, mm2px(x), mm2px(y0));
	nvgLineTo(vg, mm2px(x), mm2px(y1));
	nvgStrokeColor(vg, nvgTransRGBA(C_SILK_DIM, 60));
	nvgStrokeWidth(vg, mm2px(0.25f));
	nvgStroke(vg);
}

// Silkscreen: section rules and labels, drawn at runtime with Rack's fonts (the SVG holds no text).
struct PanelArt : Widget {
	Link* module = nullptr;
	void draw(const DrawArgs& args) override {
		NVGcontext* vg = args.vg;
		auto f = font(FONT_SANS);
		if (!f) return;

		// header
		const float tsp = 0.5f;
		text(vg, f, 13.f, 6.5f, "RASTER WEAVER", SZ_TITLE, C_SILK, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE, tsp);
		text(vg, f, 13.f + textWidthMm(vg, f, "RASTER WEAVER", SZ_TITLE, tsp) + 2.f, 6.5f, "LINK", SZ_TITLE, C_BRAND, NVG_ALIGN_LEFT | NVG_ALIGN_BASELINE, tsp);
		text(vg, f, W - 13.f, 6.5f, "OSC", SZ_SMALL, C_SILK_DIM, NVG_ALIGN_RIGHT | NVG_ALIGN_BASELINE, 0.3f);

		// macros: the number, and the macro's name in Raster Weaver once it has answered
		section(vg, f, 5.f, 116.f, MACRO_HEAD, "MACROS");
		Remote r;
		if (module) r = module->getRemote();
		for (int i = 0; i < NUM_MACROS; i++) {
			std::string n = r.macroName[i];
			if (n.empty() || n == string::f("Macro %d", i + 1)) {
				text(vg, f, macroX(i) - 1.6f, MACRO_NUM, std::to_string(i + 1), SZ_SECTION, C_SILK);
				continue;
			}
			const float right = macroX(i) + 1.0f, left = macroX(i) - 8.2f, sz = 2.8f;
			const std::string num = std::to_string(i + 1);
			const float nw = textWidthMm(vg, f, num, sz) + 0.8f;
			std::string s = fitStart(vg, f, n, sz, right - left - nw);
			const float x0 = right - textWidthMm(vg, f, s, sz) - nw;
			text(vg, f, x0, MACRO_NUM, num, sz, C_BRAND, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
			text(vg, f, x0 + nw, MACRO_NUM, s, sz, C_SILK, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
		}
		section(vg, f, 121.f, W - 5.f, MACRO_HEAD, "CROSSFADE");
		text(vg, f, XFADE_X - 7.f, MACRO_KNOB, "A", SZ_LABEL, C_SILK_DIM);
		text(vg, f, XFADE_X + 7.f, MACRO_KNOB, "B", SZ_LABEL, C_SILK_DIM);

		// stage
		section(vg, f, 5.f, W - 5.f, STAGE_HEAD, "STAGE");
		text(vg, f, GO_X, STAGE_LABEL, "GO", SZ_LABEL, C_BRAND);
		text(vg, f, PAUSE_X, STAGE_LABEL, "PAUSE", SZ_LABEL, C_SILK);
		text(vg, f, PREV_X, STAGE_LABEL, "PREV", SZ_LABEL, C_SILK);
		text(vg, f, NEXT_X, STAGE_LABEL, "NEXT", SZ_LABEL, C_SILK);
		text(vg, f, STATE_X + 8.f, STAGE_LABEL, "STATE", SZ_LABEL, C_SILK);
		text(vg, f, CLOCK_X, STAGE_LABEL, "CLOCK", SZ_LABEL, C_SILK);
		text(vg, f, RESET_X, STAGE_LABEL, "RESET", SZ_LABEL, C_SILK);
		text(vg, f, RESEND_X, STAGE_LABEL, "RESEND", SZ_LABEL, C_SILK);
		for (float x : {34.f, 63.f, 92.f, 134.f}) vline(vg, x, STAGE_HEAD + 2.5f, STAGE_JACK + 3.5f);

		// targets
		section(vg, f, 5.f, 101.f, LOWER_HEAD, "TARGETS");
		for (int t = 0; t < NUM_TARGETS; t++) {
			float bx = targetBX(t), by = targetBY(t) + T_LABEL;
			text(vg, f, bx + T_BASE, by, "BASE", SZ_SMALL, C_SILK_DIM);
			text(vg, f, bx + T_DEPTH, by, "DEPTH", SZ_SMALL, C_SILK_DIM);
			text(vg, f, bx + T_CV, by, "CV", SZ_SMALL, C_SILK_DIM);
		}

		// audio
		section(vg, f, 106.f, W - 5.f, LOWER_HEAD, "AUDIO");
		text(vg, f, AUDIO_COL[0], AUDIO_ROW1_LABEL, "IN", SZ_SMALL, C_SILK_DIM);
		text(vg, f, AUDIO_COL[1], AUDIO_ROW1_LABEL, "GAIN", SZ_SMALL, C_SILK_DIM);
		text(vg, f, AUDIO_COL[2], AUDIO_ROW1_LABEL, "DECAY", SZ_SMALL, C_SILK_DIM);
		text(vg, f, AUDIO_COL[3], AUDIO_ROW1_LABEL, "BEAT", SZ_SMALL, C_SILK_DIM);
		text(vg, f, 106.f, 92.3f, "Patch these into macros,", SZ_SMALL, C_SILK_DIM, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
		text(vg, f, 106.f, 95.7f, "targets or GO.", SZ_SMALL, C_SILK_DIM, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
		int div = module ? module->beatDiv.load() : 1;
		if (div > 1) text(vg, f, AUDIO_COL[3] + 2.6f, AUDIO_ROW1, string::f("\xC3\xB7%d", div), SZ_SMALL, C_BRAND, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
		nvgBeginPath(vg);
		nvgRoundedRect(vg, mm2px(106.5f), mm2px(AUDIO_ROW2_LABEL - 3.f), mm2px(W - 5.f - 106.5f), mm2px(127.4f - AUDIO_ROW2_LABEL + 3.f), mm2px(1.2f));
		nvgFillColor(vg, C_PLATE);
		nvgFill(vg);
		const char* outs[4] = {"LEVEL", "BASS", "TREBLE", "BEAT"};
		for (int k = 0; k < 4; k++) text(vg, f, AUDIO_COL[k], AUDIO_ROW2_LABEL, outs[k], SZ_SMALL, C_INK);
	}
};

std::vector<std::string> beatDivLabels() {
	std::vector<std::string> l;
	for (int d : BEAT_DIVS) l.push_back(d == 1 ? "Every kick" : d == 2 ? "Every 2nd kick" : string::f("Every %dth kick", d));
	return l;
}
void appendBeatItems(ui::Menu* menu, Link* m) {
	menu->addChild(createIndexSubmenuItem("BEAT fires on", beatDivLabels(),
		[=]() { int d = m->beatDiv; for (size_t i = 0; i < 5; i++) if (BEAT_DIVS[i] == d) return i; return (size_t) 0; },
		[=](size_t i) { m->beatDiv = BEAT_DIVS[i]; }));
}

struct RangePort : PJ301MPort {
	int range = 0;
	void appendContextMenu(ui::Menu* menu) override {
		if (Link* m = dynamic_cast<Link*>(module)) { menu->addChild(new ui::MenuSeparator); appendRangeItems(menu, &m->rangeMode[range]); }
	}
};
struct BeatPort : PJ301MPort {
	void appendContextMenu(ui::Menu* menu) override {
		if (Link* m = dynamic_cast<Link*>(module)) { menu->addChild(new ui::MenuSeparator); appendBeatItems(menu, m); }
	}
};

// ---- screens -------------------------------------------------------------------------------------------

struct MainDisplay : Screen {
	Link* module = nullptr;
	void drawText(NVGcontext* vg) override {
		auto f = font(FONT_MONO);
		if (!f) return;
		const float x0 = 2.2f, size = SZ_DISPLAY, pitch = 3.95f, top = 3.3f;
		const float w = wmm();
		auto line = [&](int row, const std::string& s, NVGcolor col, int align = NVG_ALIGN_LEFT, float x = -1.f) {
			text(vg, f, x >= 0.f ? x : (align == NVG_ALIGN_RIGHT ? w - x0 : x0), top + row * pitch, s, size, col, align | NVG_ALIGN_MIDDLE);
		};
		auto pair = [&](int row, const std::string& a, const std::string& v, NVGcolor col) {
			line(row, fit(vg, f, a, size, w - 24.f), col);
			line(row, v, col, NVG_ALIGN_RIGHT);
		};
		auto dot = [&](NVGcolor col) {
			nvgBeginPath(vg);
			nvgCircle(vg, mm2px(x0 + 0.9f), mm2px(top), mm2px(0.95f));
			nvgFillColor(vg, col);
			nvgFill(vg);
		};

		if (!module) {   // the module browser
			dot(C_OK);
			line(0, "RASTER WEAVER 0.9.21 \xC2\xB7 STUDIO", C_BRAND, NVG_ALIGN_LEFT, x0 + 3.f);
			line(0, "48 msg/s", C_SILK_DIM, NVG_ALIGN_RIGHT);
			pair(1, "/rw/macro/1", "0.640", C_SILK);
			pair(2, "/rw/feedback/zoom", "0.512", C_SILK);
			pair(3, "/rw/state", "3", C_SILK);
			pair(4, "/rw/go", "trigger", C_SILK);
			return;
		}

		Connection c = module->getConfig();
		std::vector<MonitorEntry> mon;
		std::string err;
		float rate;
		double lastSend;
		Remote r;
		{
			std::lock_guard<std::mutex> lk(module->monMutex);
			mon = module->monitor;
			err = module->netError;
			rate = module->msgsPerSec;
			lastSend = module->lastSend;
			r = module->remote;
		}
		const double now = nowSec();
		const bool answering = r.answering(now), looking = !answering && now - r.since < ANSWER_TIMEOUT + 0.5;
		const std::string where = string::f("%s:%d", c.host.c_str(), c.port);
		if (!err.empty()) {
			dot(C_ERR);
			line(0, "CAN'T SEND TO " + where, C_ERR, NVG_ALIGN_LEFT, x0 + 3.f);
			line(1, err, C_ERR);
			line(2, "Check the address: right-click the module > Send to.", C_SILK_DIM);
			return;
		}
		const bool active = now - lastSend < 0.3;
		if (answering) {
			dot(active ? C_OK : nvgTransRGBA(C_OK, 110));
			std::string who = "RASTER WEAVER " + r.version + (r.computer.empty() ? "" : " \xC2\xB7 " + r.computer);
			line(0, fit(vg, f, who, size, w - 24.f), C_BRAND, NVG_ALIGN_LEFT, x0 + 3.f);
			line(0, string::f("%.0f msg/s", rate), C_SILK_DIM, NVG_ALIGN_RIGHT);
		}
		else if (looking) {
			dot(nvgTransRGBA(C_SILK_DIM, 90));
			line(0, "LOOKING FOR RASTER WEAVER AT " + where, C_SILK_DIM, NVG_ALIGN_LEFT, x0 + 3.f);
		}
		else {
			dot(C_ERR);
			line(0, "NO ANSWER FROM " + where, C_ERR, NVG_ALIGN_LEFT, x0 + 3.f);
			line(0, string::f("%.0f msg/s", rate), C_SILK_DIM, NVG_ALIGN_RIGHT);
			line(1, "Is Raster Weaver running, with OSC > Receive OSC", C_SILK);
			line(2, string::f("on port %d turned on? (Raster Weaver 0.9.21 or later)", c.port), C_SILK);
			line(3, "Another computer: right-click this module > Send to.", C_SILK_DIM);
			line(4, "Values are sent anyway.", C_SILK_DIM);
			return;
		}

		int row = 1;
		if (now - r.restarted < 5.0) line(row++, "Raster Weaver restarted: sent every value again.", C_OK);
		std::vector<const MonitorEntry*> shown;
		for (const MonitorEntry& m : mon) if (now - m.time <= MONITOR_HOLD) shown.push_back(&m);
		if (shown.empty()) {
			if (row > 1) return;
			line(1, "Turn a macro knob, or patch CV into one.", C_SILK);
			line(2, "To drive any other control: click a target screen", C_SILK_DIM);
			line(3, "below, then touch the control in Raster Weaver.", C_SILK_DIM);
			return;
		}
		const int rows = 5 - row;
		int extra = (int) shown.size() - rows;
		for (int k = 0; k < rows && k < (int) shown.size(); k++) {
			if (k == rows - 1 && extra > 0) { line(row + k, string::f("+ %d more", extra + 1), C_SILK_DIM); break; }
			const MonitorEntry* m = shown[k];
			float age = float(now - m->time);
			pair(row + k, m->address, m->value, age < 0.3f ? C_SILK : nvgLerpRGBA(C_SILK, C_SILK_DIM, std::min(1.f, age / 1.5f)));
		}
	}
};

struct ReadoutDisplay : Screen {
	Link* module = nullptr;
	bool bpm = false;
	void drawText(NVGcontext* vg) override {
		auto f = font(FONT_SEG);
		std::string s, ghost = bpm ? "888.8" : "8";
		if (bpm) s = !module ? "120.0" : module->clockActive ? string::f("%5.1f", module->slots[S_BPM].v.load()) : "---.-";
		else s = !module ? "3" : string::f("%d", (int) module->slots[S_STATE].v.load());
		const int align = NVG_ALIGN_RIGHT | NVG_ALIGN_MIDDLE;
		text(vg, f, wmm() - 1.4f, hmm() / 2, ghost, 4.2f, nvgTransRGBA(C_BRAND, 26), align);   // unlit segments
		text(vg, f, wmm() - 1.4f, hmm() / 2, s, 4.2f, C_BRAND, align);
		if (bpm) text(vg, font(FONT_MONO), 1.4f, hmm() / 2, "BPM", SZ_SMALL, C_SILK_DIM, NVG_ALIGN_LEFT | NVG_ALIGN_MIDDLE);
	}
};

}  // namespace

struct LinkWidget : ModuleWidget {
	LinkWidget(Link* module) {
		setModule(module);
		setPanel(createPanel(asset::plugin(pluginInstance, "res/RasterWeaverLink.svg")));
		addChild(createWidget<QuietScrew>(Vec(RACK_GRID_WIDTH, 0)));
		addChild(createWidget<QuietScrew>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));

		PanelArt* art = new PanelArt;
		art->module = module;
		art->box.size = box.size;
		addChild(art);

		auto place = [&](Widget* s, float x, float y, float w, float h) {
			s->box.pos = mm2px(Vec(x, y));
			s->box.size = mm2px(Vec(w, h));
			addChild(s);
		};
		MainDisplay* main = new MainDisplay;
		main->module = module;
		place(main, 5.f, DISPLAY_Y, W - 10.f, DISPLAY_H);
		auto ranged = [&](float x, float y, int input, int r) {
			RangePort* p = createInputCentered<RangePort>(mm2px(Vec(x, y)), module, input);
			p->range = r;
			addInput(p);
		};

		// macros & crossfader
		for (int i = 0; i < NUM_MACROS; i++) {
			addChild(createLightCentered<SmallLight<BrandLight>>(mm2px(Vec(macroX(i) + 2.4f, MACRO_NUM)), module, Link::MACRO_LIGHT + i));
			addParam(createParamCentered<RoundSmallBlackKnob>(mm2px(Vec(macroX(i), MACRO_KNOB)), module, Link::MACRO_PARAM + i));
			ranged(macroX(i), MACRO_JACK, Link::MACRO_INPUT + i, R_MACRO + i);
		}
		addChild(createLightCentered<SmallLight<BrandLight>>(mm2px(Vec(XFADE_X, MACRO_NUM)), module, Link::XFADE_LIGHT));
		addParam(createParamCentered<RoundSmallBlackKnob>(mm2px(Vec(XFADE_X, MACRO_KNOB)), module, Link::XFADE_PARAM));
		ranged(XFADE_X, MACRO_JACK, Link::XFADE_INPUT, R_XFADE);

		// stage
		addParam(createLightParamCentered<VCVLightBezel<BrandLight>>(mm2px(Vec(GO_X, STAGE_CTRL)), module, Link::GO_PARAM, Link::GO_LIGHT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(GO_X, STAGE_JACK)), module, Link::GO_INPUT));
		addParam(createLightParamCentered<VCVLightLatch<MediumSimpleLight<BrandLight>>>(mm2px(Vec(PAUSE_X, STAGE_CTRL)), module, Link::PAUSE_PARAM, Link::PAUSE_LIGHT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(PAUSE_X, STAGE_JACK)), module, Link::PAUSE_INPUT));
		addParam(createParamCentered<VCVButton>(mm2px(Vec(PREV_X, STAGE_CTRL)), module, Link::PREV_PARAM));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(PREV_X, STAGE_JACK)), module, Link::PREV_INPUT));
		addParam(createParamCentered<VCVButton>(mm2px(Vec(NEXT_X, STAGE_CTRL)), module, Link::NEXT_PARAM));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(NEXT_X, STAGE_JACK)), module, Link::NEXT_INPUT));
		addParam(createParamCentered<RoundSmallBlackKnob>(mm2px(Vec(STATE_X, STAGE_CTRL)), module, Link::STATE_PARAM));
		ReadoutDisplay* state = new ReadoutDisplay;
		state->module = module;
		place(state, STATE_X + 5.5f, STAGE_CTRL - 3.6f, 9.f, 7.2f);
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(STATE_X, STAGE_JACK)), module, Link::STATE_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(CLOCK_X, STAGE_CTRL)), module, Link::CLOCK_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(RESET_X, STAGE_CTRL)), module, Link::RESET_INPUT));
		ReadoutDisplay* bpm = new ReadoutDisplay;
		bpm->module = module;
		bpm->bpm = true;
		place(bpm, CLOCK_X - 4.f, STAGE_JACK - 3.6f, RESET_X - CLOCK_X + 8.f, 7.2f);
		addParam(createParamCentered<VCVButton>(mm2px(Vec(RESEND_X, STAGE_CTRL)), module, Link::RESEND_PARAM));

		// targets
		static const char* const names[NUM_TARGETS] = {"Feedback \xE2\x80\xBA Zoom", "Feedback \xE2\x80\xBA Rotate", "Noise \xE2\x80\xBA Detail", ""};
		static const char* const ranges[NUM_TARGETS] = {"0.95\xE2\x80\xA6" "1.10", "-45\xE2\x80\xA6" "45", "0.30", ""};
		for (int t = 0; t < NUM_TARGETS; t++) {
			const float bx = targetBX(t), by = targetBY(t);
			TargetScreen* s = new TargetScreen;
			s->host = module;
			s->index = t;
			s->previewName = names[t];
			s->previewRange = ranges[t];
			place(s, bx, by, TARGET_W, TARGET_SCREEN_H);
			addParam(createParamCentered<TargetKnob>(mm2px(Vec(bx + T_BASE, by + T_CTRL)), module, Link::BASE_PARAM + t));
			addParam(createParamCentered<Trimpot>(mm2px(Vec(bx + T_DEPTH, by + T_CTRL)), module, Link::DEPTH_PARAM + t));
			addInput(createInputCentered<TargetPort>(mm2px(Vec(bx + T_CV, by + T_CTRL)), module, Link::TARGET_INPUT + t));
		}

		// audio
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(AUDIO_COL[0], AUDIO_ROW1)), module, Link::AUDIO_INPUT));
		addParam(createParamCentered<Trimpot>(mm2px(Vec(AUDIO_COL[1], AUDIO_ROW1)), module, Link::GAIN_PARAM));
		addParam(createParamCentered<Trimpot>(mm2px(Vec(AUDIO_COL[2], AUDIO_ROW1)), module, Link::DECAY_PARAM));
		addChild(createLightCentered<MediumLight<BrandLight>>(mm2px(Vec(AUDIO_COL[3], AUDIO_ROW1)), module, Link::BEAT_LIGHT));
		for (int k = 0; k < 3; k++)
			addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(AUDIO_COL[k], AUDIO_ROW2)), module, Link::LEVEL_OUTPUT + k));
		addOutput(createOutputCentered<BeatPort>(mm2px(Vec(AUDIO_COL[3], AUDIO_ROW2)), module, Link::BEAT_OUTPUT));
	}

	void appendContextMenu(ui::Menu* menu) override {
		Link* m = dynamic_cast<Link*>(module);
		if (!m) return;
		const double now = nowSec();
		m->scanUntil = now + 4.0;   // look for Raster Weaver on the network while the menu is open
		menu->addChild(new ui::MenuSeparator);
		Connection c = m->getConfig();
		menu->addChild(createSubmenuItem("Send to", string::f("%s:%d", c.host.c_str(), c.port), [=](ui::Menu* sub) {
			m->scanUntil = nowSec() + 4.0;
			Remote r = m->getRemote();
			const double t = nowSec();
			const bool localUp = t - r.local.time < 60.0;
			sub->addChild(createMenuLabel(string::f("Raster Weaver answering on port %d:", c.port)));
			sub->addChild(createCheckMenuItem("This computer  127.0.0.1", localUp ? r.local.version : "not answering",
				[=]() { return c.host == "127.0.0.1" || c.host == "localhost"; }, [=]() { m->editConfig([](Connection& k) { k.host = "127.0.0.1"; }); }));
			int n = 0;
			for (const Remote::Found& f : r.found) {
				// this computer answers a search on its network address too: it is listed once, above
				if (t - f.time > 60.0 || (localUp && f.computer == r.local.computer)) continue;
				n++;
				const bool cur = f.ip == c.host;
				const std::string ip = f.ip;
				sub->addChild(createCheckMenuItem((f.computer.empty() ? f.ip : f.computer) + "  " + f.ip, f.version, [=]() { return cur; }, [=]() { m->editConfig([&](Connection& k) { k.host = ip; }); }));
			}
			if (n == 0) sub->addChild(createMenuLabel("  (no other computer answered yet)"));
			sub->addChild(new ui::MenuSeparator);
			sub->addChild(createMenuLabel("Or type the address, then Enter:"));
			CommitField* h = new CommitField;
			h->text = c.host;
			h->placeholder = "127.0.0.1";
			h->onEnterOnly = true;
			h->focusOnce = false;
			h->commit = [=](const std::string& s) { m->editConfig([&](Connection& k) { k.host = osc::cleanAddress(s); }); };
			sub->addChild(h);
			sub->addChild(createMenuLabel("Port, then Enter (Raster Weaver's default is 9000):"));
			CommitField* p = new CommitField;
			p->text = std::to_string(c.port);
			p->placeholder = "9000";
			p->focusOnce = false;
			p->onEnterOnly = true;
			p->commit = [=](const std::string& s) {
				int v = std::atoi(s.c_str());
				if (v >= 1 && v <= 65535) m->editConfig([&](Connection& k) { k.port = v; });
			};
			sub->addChild(p);
			sub->addChild(createMenuItem("Reset to 127.0.0.1:9000", "", [=]() { m->editConfig([](Connection& k) { k.host = "127.0.0.1"; k.port = 9000; }); }));
		}));
		std::vector<std::string> rates;
		for (int r : RATES) rates.push_back(string::f("%d Hz", r));
		menu->addChild(createIndexSubmenuItem("Send rate", rates,
			[=]() { int r = m->getConfig().rate; for (size_t i = 0; i < rates.size(); i++) if (RATES[i] == r) return i; return (size_t) 1; },
			[=](size_t i) { m->editConfig([&](Connection& k) { k.rate = RATES[i]; }); }));
		std::vector<std::string> pp;
		const int det = m->detectedPpqn;
		pp.push_back(det ? string::f("Auto (now %d)", det) : "Auto");
		for (int q : PPQNS) pp.push_back(std::to_string(q));
		menu->addChild(createIndexSubmenuItem("Clock pulses per beat", pp,
			[=]() { int q = m->ppqn; if (q == 0) return (size_t) 0; for (size_t i = 0; i < 8; i++) if (PPQNS[i] == q) return i + 1; return (size_t) 0; },
			[=](size_t i) { m->ppqn = i == 0 ? 0 : PPQNS[i - 1]; }));
		appendBeatItems(menu, m);
		menu->addChild(new ui::MenuSeparator);
		appendTargetList(menu, m);
		menu->addChild(createMenuItem("Add 8 more targets", "Raster Weaver Targets, to the right", [=]() { addTargetsModule(this); }));
		menu->addChild(new ui::MenuSeparator);
		menu->addChild(createMenuItem("Raster Weaver manual (OSC)", "", []() { system::openBrowser("https://meltedelectronics.com/raster-weaver/manual/"); }));
	}
};

Model* modelLink = createModel<Link, LinkWidget>("RasterWeaverLink");
