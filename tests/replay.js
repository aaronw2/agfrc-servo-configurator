// Run scenarios recorded from the Python implementation through agfrc.js.
// stdin: [{name, run, args, exchanges: [[txHex, rxHex], ...], result|error}]
"use strict";
const assert = require("node:assert");
const Agfrc = require("../webhid_app/agfrc.js");
const bin = h => Uint8Array.from(Buffer.from(h, "hex"));
const hex = b => Buffer.from(b).toString("hex");

const runs = {
  write: (dev, a) => dev.writeParams(a.changes),
  restore: (dev, a) => dev.restore(bin(a.file)),
  load: (_, a) => Agfrc.hex(Agfrc.loadConfig(bin(a.file), a.family)),
  save: (_, a) => Agfrc.hex(Agfrc.saveSvo(a.family, bin(a.config))),
};

(async () => {
  const cases = JSON.parse(require("node:fs").readFileSync(0));
  for (const c of cases) {
    let i = 0;
    const dev = new Agfrc.Device(async frame => {
      assert.ok(i < c.exchanges.length, `${c.name}: extra frame ${hex(frame)}`);
      const [tx, rx] = c.exchanges[i++];
      assert.equal(hex(frame), tx, `${c.name}: frame ${i}`);
      return bin(rx);
    }, {sleep: async () => {}, indicator: true, random: n => new Uint8Array(n).fill(0xA5)});
    let result, error = false;
    try {
      if (c.exchanges.length) await dev.connect();
      result = await runs[c.run](dev, c.args);
    } catch (e) {
      if (e.code === "ERR_ASSERTION") throw e;
      error = true;
      if (!c.error) throw new Error(`${c.name}: ${e.message}`);
    }
    assert.equal(error, !!c.error, `${c.name}: expected an error`);
    assert.equal(i, c.exchanges.length, `${c.name}: too few frames`);
    if (!error) assert.deepEqual(JSON.parse(JSON.stringify(result)), c.result, c.name);
  }
  console.log(`${cases.length} cases match`);
})().catch(e => { console.error(e.message); process.exit(1); });
