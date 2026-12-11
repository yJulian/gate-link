// A Matter controller (matter.js) for test_matter.py, as Home Assistant is
// one: adds the device over Bluetooth, then reads, subscribes and sends
// commands over the network.
//
// JSON lines on stdin and stdout. Python asks `{id, cmd, ...}` and gets
// `{id, result}` or `{id, error}`; `{report: ...}` is a subscribed attribute
// or event. Python also is the Bluetooth radio (ble.py): `{ble: ...}`.

import { createInterface } from "node:readline";

import "@matter/nodejs";

import { Bytes, Environment, Logger, Seconds } from "@matter/general";
import { ControllerBehavior, ServerNode } from "@matter/node";
import { OnOffClient } from "@matter/node/behaviors/on-off";
import { ClosureControlClient } from "@matter/node/behaviors/closure-control";
import { GroupsClient } from "@matter/node/behaviors/groups";
import { IdentifyClient } from "@matter/node/behaviors/identify";
import { ScenesManagementClient } from "@matter/node/behaviors/scenes-management";
import { Ble, BleChannel, BleScanner, BtpCodec, BtpSessionHandler, MatterBle } from "@matter/protocol";

Logger.destinations.default.write = text => process.stderr.write(text + "\n");

const send = message =>
    process.stdout.write(
        JSON.stringify(message, (_, v) => (typeof v === "bigint" ? Number(v) : v instanceof Uint8Array ? Bytes.toHex(v) : v)) + "\n",
    );

// ---------------------------------------------------------------- Bluetooth

const radio = {
    found: () => {},
    data: () => {},
    disconnected: () => {},
    pending: undefined,
    /** Asks Python to do something and waits until it's done. */
    ask(ble, fields = {}) {
        // One after the other, as GATT does it anyway.
        const previous = radio.pending ?? Promise.resolve();
        const done = previous.then(
            () =>
                new Promise((resolve, reject) => {
                    radio.done = error => (error ? reject(new Error(error)) : resolve());
                    send({ ble, ...fields });
                }),
        );
        radio.pending = done.catch(() => {});
        return done;
    },
};

class Channel extends BleChannel {
    #closers = new Set();
    #session;
    name = "ble://emulator";

    static async open(listener) {
        const channel = new Channel();
        await radio.ask("connect");
        const size = MatterBle.MAXIMUM_BTP_MTU;
        const response = new Promise(resolve => (radio.data = resolve));
        await radio.ask("write", {
            data: Bytes.toHex(
                BtpCodec.encodeBtpHandshakeRequest({
                    versions: MatterBle.BTP_SUPPORTED_VERSIONS,
                    attMtu: size,
                    clientWindowSize: 6,
                }),
            ),
        });
        await radio.ask("subscribe");
        channel.#session = await BtpSessionHandler.createAsCentral(
            await response,
            data => radio.ask("write", { data: Bytes.toHex(data) }),
            () => radio.ask("disconnect"),
            async data => listener(channel, data),
            size,
        );
        radio.data = data => channel.#session.handleIncomingBleData(data);
        radio.disconnected = () => channel.#lost();
        return channel;
    }

    #lost() {
        this.#closers.forEach(closer => closer());
        this.#closers.clear();
        this.emitClosed();
    }

    send(data) {
        return this.#session.sendMatterMessage(data);
    }

    async close() {
        await this.#session.close();
        this.#lost();
    }

    onClose(listener) {
        this.#closers.add(listener);
        return { close: async () => void this.#closers.delete(listener) };
    }

    [Symbol.asyncIterator]() {
        throw new Error("not used by a central");
    }
}

class PythonBle extends Ble {
    #listener;
    scanner = new BleScanner({
        setDiscoveryCallback: callback => (radio.found = data => callback({ address: "emulator" }, data)),
        startScanning: () => radio.ask("scan", { on: true }),
        stopScanning: () => radio.ask("scan", { on: false }),
    });
    centralInterface = {
        openChannel: () => Channel.open(this.#listener),
        onData: listener => {
            this.#listener = listener;
            return { close: async () => {} };
        },
        supports: type => type === "ble",
        close: async () => {},
    };
}

// --------------------------------------------------------------- controller

const environment = Environment.default;
environment.vars.set("storage.path", process.argv[2]);
environment.set(Ble, new PythonBle());

const controller = await ServerNode.create(ServerNode.RootEndpoint.with(ControllerBehavior), {
    environment,
    id: "controller",
    controller: { adminFabricLabel: "gate-link tests", ble: true },
    network: { port: 0, ble: false },
});
await controller.start();

let device;

const COMMANDS = {
    /** Adds the device that shows `pairingCode` to `wifi` or `thread`. */
    async commission({ pairingCode, wifi, thread }) {
        device = await controller.peers.commission({
            pairingCode,
            timeout: Seconds(120),
            // The device has the test certificates.
            onAttestationFailure: true,
            wifiNetwork: wifi && { wifiSsid: wifi.ssid, wifiCredentials: wifi.password },
            threadNetwork: thread && { operationalDataset: thread },
        });
    },

    /** Every endpoint: its device types, and the state of each cluster. */
    async describe() {
        return Object.fromEntries(
            [...device.endpoints].map(endpoint => [
                endpoint.number,
                Object.fromEntries(
                    Object.keys(endpoint.behaviors.supported).map(id => [id, endpoint.maybeStateOf(id)]),
                ),
            ]),
        );
    },

    /** What the subscription says about a cluster right now. */
    async state({ endpoint, cluster }) {
        return device.endpoints.for(endpoint).stateOf(cluster);
    },

    async invoke({ endpoint, cluster, command, fields }) {
        const client = {
            onOff: OnOffClient,
            closureControl: ClosureControlClient,
            identify: IdentifyClient,
            groups: GroupsClient,
            scenesManagement: ScenesManagementClient,
        }[cluster];
        return device.endpoints.for(endpoint).commandsOf(client)[command](fields);
    },

    async decommission() {
        await device.decommission();
    },
};

for await (const line of createInterface({ input: process.stdin })) {
    const message = JSON.parse(line);
    if (message.ble === "done") {
        radio.done(message.error);
    } else if (message.ble === "found") {
        radio.found(Bytes.fromHex(message.data));
    } else if (message.ble === "data") {
        radio.data(Bytes.fromHex(message.data));
    } else if (message.ble === "disconnected") {
        radio.disconnected();
    } else {
        COMMANDS[message.cmd](message).then(
            result => send({ id: message.id, result: result ?? null }),
            error => send({ id: message.id, error: `${error.stack}\n${error.cause?.stack ?? ""}`, code: error.code }),
        );
    }
}
process.exit(0);
