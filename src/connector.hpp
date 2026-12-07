#pragma once

#include <lil/intel.h>
#include <stddef.h>
#include <stdint.h>
#include <type_traits>

#include "src/gpu.hpp"

template <Generation G>
struct Connector final : ConnectorOps<G> {
	// Allocates count connectors, to be filled out by the caller; type selects what the members do.
	static Connector *allocate(size_t count) {
		static_assert(
		    sizeof(Connector) == sizeof(LilConnector) && std::is_standard_layout_v<Connector>
		);

		auto connectors = static_cast<Connector *>(lil_malloc(sizeof(Connector) * count));
		for (size_t i = 0; i < count; i++)
			new (&connectors[i]) Connector{};
		return connectors;
	}

	static Connector *from(LilConnector *connector) { return static_cast<Connector *>(connector); }

private:
	Connector() : ConnectorOps<G>{} {
		static_assert(
		    requires(ConnectorOps<G> &ops, GpuImpl<G> *gpu) {
			    ops.connected(gpu);
			    ops.info(gpu);
		    }, "ConnectorOps<G> must provide connected() and info()"
		);

		this->is_connected = [](LilGpu *gpu, LilConnector *connector) {
			return from(connector)->connected(GpuImpl<G>::from(gpu));
		};
		this->get_connector_info = [](LilGpu *gpu, LilConnector *connector) {
			return from(connector)->info(GpuImpl<G>::from(gpu));
		};

		if constexpr (requires(Connector &c, GpuImpl<G> *gpu) { c.port_state(gpu); }) {
			this->get_state = [](LilGpu *gpu, LilConnector *connector) {
				return from(connector)->port_state(GpuImpl<G>::from(gpu));
			};
			this->set_state = [](LilGpu *gpu, LilConnector *connector, uint32_t state) {
				from(connector)->set_port_state(GpuImpl<G>::from(gpu), state);
			};
		}
	}
};
