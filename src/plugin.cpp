#include "targets.hpp"

Plugin* pluginInstance;

namespace rwl {
std::atomic<uint32_t> gLearnTicket{0};
}

void init(Plugin* p) {
	pluginInstance = p;
	p->addModel(modelLink);
	p->addModel(modelTargets);
}
