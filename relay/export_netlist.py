#!/usr/bin/env python3
"""Export the 4-bit adder relay netlist as JSON.

The JSON feeds the interactive relay schematic on the popularisation page:
relays (coil nodes, contacts), input nodes, output nodes and the supply
nodes.  The browser re-implements the same contact-level fixed point, so the
page shows the real topology, not a drawing made by hand.
"""

import json

from relay import GND, VCC, build_adder


def main():
    circuit, a_nodes, b_nodes, s_nodes, cin, cout = build_adder()
    data = {
        "vcc": VCC,
        "gnd": GND,
        "inputs": list(a_nodes) + list(b_nodes) + [cin],
        "outputs": {"S": list(s_nodes), "Cout": cout},
        "carries": [f"carry{i}" for i in range(1, 4)],
        "relays": [
            {
                "name": relay.name,
                "coil": [relay.coil_a, relay.coil_b],
                "contacts": [
                    {"kind": contact.kind, "a": contact.a, "b": contact.b}
                    for contact in relay.contacts
                ],
            }
            for relay in circuit.relays
        ],
    }
    print(json.dumps(data, ensure_ascii=False, separators=(",", ":")))


if __name__ == "__main__":
    main()
