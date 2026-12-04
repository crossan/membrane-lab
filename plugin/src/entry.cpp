// The CLAP entry point: one plugin, Membrane.

#include "MembranePlugin.h"

#include <clap/clap.h>

#include <cstring>

namespace {

uint32_t pluginCount(const clap_plugin_factory*) { return 1; }

const clap_plugin_descriptor* pluginDescriptor(const clap_plugin_factory*, uint32_t index) {
    return index == 0 ? membrane::MembranePlugin::descriptor() : nullptr;
}

const clap_plugin* createPlugin(const clap_plugin_factory*, const clap_host* host, const char* id) {
    if (!clap_version_is_compatible(host->clap_version)) return nullptr;
    if (std::strcmp(id, membrane::MembranePlugin::descriptor()->id) != 0) return nullptr;
    // clap-helpers deletes the object when the host calls destroy().
    auto* plugin = new membrane::MembranePlugin(host);
    return plugin->clapPlugin();
}

const clap_plugin_factory factory = {pluginCount, pluginDescriptor, createPlugin};

bool entryInit(const char*) { return true; }
void entryDeinit() {}
const void* entryGetFactory(const char* id) {
    return std::strcmp(id, CLAP_PLUGIN_FACTORY_ID) == 0 ? &factory : nullptr;
}

} // namespace

extern "C" CLAP_EXPORT const clap_plugin_entry clap_entry = {CLAP_VERSION, entryInit, entryDeinit, entryGetFactory};
