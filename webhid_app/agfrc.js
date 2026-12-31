"use strict";
/* AGFRC V3 protocol for the browser. A port of agfrc_configurator/agfrc.py:
 * tests/ replays the Python side's traffic and requires identical bytes, so
 * change both together. PROTOCOL.md explains the maps. */
const Agfrc = (() => {
  const MAX_CHUNK = 0x3B, SVO_SIZE = 95;
  const COMMAND_GAP = 50;   // ms; an A73CHLW2 misses commands that follow without a pause
  const CMD = {CONNECT: 0x91, INIT: 0x90, POLL: 0x8A, READ: 0xCD, WRITE: 0xCB,
               INDICATOR: 0x9A};
  const NO_SERVO = "servo not detected — reseat servo / replug dongle";
  const hex = b => Array.from(b, x => x.toString(16).padStart(2, "0")).join(" ");
  const unhex = s => Uint8Array.from(s.replace(/\s/g, "").match(/../g) || [], h => parseInt(h, 16));
  const ascii = b => String.fromCharCode(...b);
  const pad = n => String(n).padStart(2, "0");
  const round = (v, digits) => Number(v.toFixed(digits));

  /* -- parameters -------------------------------------------------- */
  const pct = r => round(r / 255 * 100, 1);
  const pctRaw = p => Math.max(0, Math.min(255, Math.round(p / 100 * 255)));

  function param(name, label, group, kind, get, put, min = null, max = null, step = 1, unit = "", options = null) {
    return {name, label, group, kind, get, put, min, max, step, unit, options, readonly: !put};
  }
  const u8 = (name, label, off, min, max, group = "motion") =>
    param(name, label, group, "int", c => c[off], (c, v) => { c[off] = v; }, min, max);
  const be16 = (name, label, off, min, max, mirror, get, group = "motion") =>
    param(name, label, group, "int", get || (c => c[off] << 8 | c[off + 1]),
      (c, v) => { for (const o of [off, ...mirror]) { c[o] = v >> 8; c[o + 1] = v & 0xFF; } }, min, max);
  const duty = (name, label, off) =>
    param(name, label, "overload", "float", c => pct(c[off]), (c, v) => { c[off] = pctRaw(v); }, 0, 100, 0.1, "%");
  const secs = (name, label, off, scale, max) =>
    param(name, label, "overload", "float", c => round(c[off] * scale, 2),
      (c, v) => { c[off] = Math.min(255, Math.round(v / scale)); }, 0, max, 0.01, "s");
  const pwm = (put, get, min = 9.8) =>
    param("pwm", "PWM Power", "motion", "float", c => pct(get(c)), (c, v) => put(c, pctRaw(v)), min, 100, 0.1, "%");
  const bit = (name, label, off, mask, group = "options") =>
    param(name, label, group, "bool", c => !!(c[off] & mask),
      (c, v) => { c[off] = v ? c[off] | mask : c[off] & ~mask; });
  const pick = (name, label, get, put, values, labels) =>
    param(name, label, "options", "enum", get, put, null, null, 1, "", values.map(v => [v, labels[v]]));

  const SOFT = [["off", "Off"], ...Array.from({length: 10}, (_, i) => [String(i + 1), `Level ${i + 1}`])];
  const LOSE = {release: "Release", keep: "Keep Position", neutral: "Go Neutral Position",
                coast: "Coast (NON-STANDARD firmware only)"};
  // "coast" needs non-standard firmware; the original firmware treats it as "release".
  const LOSE_851 = {release: 0, coast: 0x08, keep: 0x40, neutral: 0x48};
  const RADIO = {none: "Normal", sanwa_sr: "SANWA SR", futaba_sr: "FUTABA SR", futaba_ur: "FUTABA UR"};

  const soft = (off, flag) => param("soft_start", "Soft Start", "motion", "enum",
    c => c[off] <= 10 && (!flag || c[flag[0]] & flag[1]) ? String(Math.max(1, c[off])) : "off",
    (c, v) => {
      c[off] = v === "off" ? 0xFF : Number(v);
      if (flag) c[flag[0]] = v === "off" ? c[flag[0]] & ~flag[1] : c[flag[0]] | flag[1];
    }, null, null, 1, "", SOFT);
  function nameAt(cfg, off) {
    let raw = Array.from(cfg.slice(off, off + 8));
    if (raw.includes(0)) raw = raw.slice(0, raw.indexOf(0));
    return ascii(raw.filter(b => b >= 32 && b < 127)).replace(/[* ]+$/, "");
  }

  /* 850 and 855 */
  const inv850 = param("inversion", "Inversion", "options", "bool", c => !!(c[0x25] & 2),
    (c, v) => { if (!!(c[0x25] & 2) !== v) c[0x25] ^= 3; });
  const PPM_NORMAL = unhex("3bd00bf6"), PPM_SANWA = unhex("0b3e031c"), PPM_FUTABA = unhex("191f0ac4");
  const olp = (timeOff, dutyOff, stride, scale, max) => [1, 2, 3].flatMap(i => [
    secs(`olp${i}_time`, `Level ${i} time`, timeOff + stride * (i - 1), scale, max),
    duty(`olp${i}_pct`, `Level ${i} duty`, dutyOff + stride * (i - 1))]);

  const P850 = [
    u8("travel_r", "Travel Range R", 4, 1, 255),
    u8("travel_l", "Travel Range L", 5, 1, 255),
    param("neutral", "Neutral", "motion", "int", c => c[6] - 0x80, (c, v) => { c[6] = v + 0x80; }, -25, 25),
    be16("damping", "Damping Factor", 0x0A, 50, 600, [0x27, 0x29, 0x2B],
      c => { const o = c[0x26] & 0x40 ? 0x27 : 0x0A; return c[o] << 8 | c[o + 1]; }),
    u8("sensitivity", "Sensitivity", 0x0C, 5, 100),
    pwm((c, r) => { c[0x11] = c[0x12] = c[0x13] = r; c[0x0F] = r - 0x14; },
      c => c[0x26] & 0x40 ? c[0x13] : c[0x12]),
    soft(7, [0x25, 0x10]),
    bit("olp", "Overload Protection", 0x25, 0x80, "overload"),
    ...olp(0x36, 0x35, 2, 0.102, 25.5),
    pick("loseppm", "Lose PPM Protection",
      c => !(c[0x25] & 0x40) ? "release" : c[0x25] & 0x20 ? "neutral" : "keep",
      (c, v) => { c[0x25] = c[0x25] & 0x9F | {release: 0, keep: 0x40, neutral: 0x60}[v]; },
      ["release", "keep", "neutral"], LOSE),
    inv850,
    pick("radio", "Radio Mode",
      c => c[0x25] & 8 ? "futaba_sr" : c[0x25] & 4 ? "sanwa_sr" : "none",
      (c, v) => {
        c[0x25] = c[0x25] & 0xF3 | {none: 0, futaba_sr: 8, sanwa_sr: 4}[v];
        if (v === "futaba_sr") c.set(PPM_FUTABA);
        else if (v === "sanwa_sr") c.set(PPM_SANWA);
        else if ((c[2] << 8 | c[3]) * 0.163265 < 490) c.set(PPM_NORMAL);
      }, ["none", "sanwa_sr", "futaba_sr"], RADIO),
    param("name", "Servo Name", "options", "text", c => nameAt(c, 0x40),
      (c, v) => c.set(Array.from(v.padEnd(8, "*"), x => x.charCodeAt(0)), 0x40)),
    param("min_power", "Minimum Power", "advanced", "int", c => c[0x15], (c, v) => {
      c[0x14] = v + 8; c[0x15] = v; c[0x16] = v > 4 ? v - 4 : 1; c[0x17] = v > 8 ? v - 8 : 1;
    }, 1, 247),
    be16("sysamp", "System Amplification", 8, 6, 255, [0x19, 0x1B, 0x1D], null, "advanced"),
  ];
  const P855 = [
    pwm((c, r) => { c[0x12] = r; }, c => c[0x12], 0.8),
    param("proptl", "Protection Time", "overload", "float", c => round(c[0x36] * 0.1, 1),
      (c, v) => { c[0x36] = Math.min(255, Math.round(v * 10)); }, 0, 25.5, 0.1, "s"),
    inv850,
  ];

  /* 851 */
  const pwm6 = pwm((c, r) => { c[6] = r; }, c => c[6]);
  const P851 = [
    u8("travel_r", "Travel Range R", 8, 10, 255),
    u8("travel_l", "Travel Range L", 9, 10, 255),
    param("neutral", "Neutral", "motion", "int", c => (c[0x16] | c[0x17] << 8) << 16 >> 16,
      (c, v) => { c[0x16] = v & 0xFF; c[0x17] = v >> 8 & 0xFF; }, -25, 25),
    u8("damping", "Damping Factor", 1, 1, 255),
    u8("sensitivity", "Sensitivity", 2, 5, 100),
    pwm6, soft(0x0A),
    ...olp(0x0F, 0x0C, 1, 0.077, 18),
    pick("loseppm", "Lose PPM Protection",
      c => Object.keys(LOSE_851).find(k => (c[0x14] & 0x48) === LOSE_851[k]),
      (c, v) => { c[0x14] = c[0x14] & 0xB7 | LOSE_851[v]; },
      ["release", "keep", "neutral", "coast"], LOSE),
    bit("inversion", "Inversion", 0x14, 1),
    pick("radio", "Radio Mode",
      c => c[0x14] & 0x10 ? "futaba_sr" : !(c[0x14] & 0x80) ? "none" : c[0x12] === 0x8F ? "futaba_ur" : "sanwa_sr",
      (c, v) => {
        c[0x14] = c[0x14] & 0x6F | {none: 0, futaba_sr: 0x10, sanwa_sr: 0x80, futaba_ur: 0x80}[v];
        if (v === "sanwa_sr") c[0x12] = 0xDC;
        else if (v === "futaba_ur") c[0x12] = 0x8F;
      }, ["none", "sanwa_sr", "futaba_sr", "futaba_ur"], RADIO),
    u8("min_power", "Minimum Power", 7, 1, 255, "advanced"),
    u8("sysamp", "System Amplification", 0, 6, 255, "advanced"),
  ];
  const P851_LIMITS = [
    param("otp", "Over-temperature Limit", "overload", "int", c => c[0x18],
      (c, v) => { c[0x18] = v; }, 50, 100, 1, "°C"),
    param("ocp", "Over-current Limit", "overload", "float", c => c[0x19] / 10,
      (c, v) => { c[0x19] = Math.round(v * 10); }, 1, 20, 0.1, "A"),
  ];

  /* 438 */
  const P438 = [
    param("travel", "Travel Range", "motion", "int", c => c[9], (c, v) => { c[8] = c[9] = v; }, 130, 255),
    param("neutral", "Neutral", "motion", "int", c => (c[4] + 0x10) << 24 >> 24,
      (c, v) => { c[4] = (v - 0x10) & 0xFF; c[5] = v + 0x2F; }, -14, 14),
    u8("damping", "Damping Factor", 1, 5, 100),
    param("sensitivity", "Sensitivity (raw)", "motion", "int", c => c[2], null, 0, 255),
    pwm6,
    param("soft_start", "Soft Start", "motion", "bool", c => c[0x0A] <= 10, (c, v) => { c[0x0A] = v ? 10 : 0xFF; }),
    ...olp(0x0D, 0x0C, 2, 0.077, 19.6),
    pick("loseppm", "Lose PPM Protection", c => c[0x14] & 0x20 ? "keep" : "release",
      (c, v) => { c[0x14] = c[0x14] & 0xDF | (v === "keep" ? 0x20 : 0); }, ["release", "keep"], LOSE),
    bit("inversion", "Inversion", 0x14, 1),
    pick("radio", "Radio Mode", c => c[0x14] & 0x10 ? "futaba_sr" : "none",
      (c, v) => { c[0x14] = c[0x14] & 0xEF | (v === "futaba_sr" ? 0x10 : 0); }, ["none", "futaba_sr"], RADIO),
    u8("min_power", "Minimum Power", 7, 1, 255, "advanced"),
    u8("sysamp", "System Amplification", 0, 6, 255, "advanced"),
  ];

  const FAMILIES = {
    "850": {length: 95, params: P850, addr: 0, name: 0x40, date: 0x30},
    "851": {length: 43, params: P851, addr: 0, name: 0x22, date: 0x1F},
    "855": {length: 95, params: P855, addr: 0, name: 0x40, date: 0x30},
    "438": {length: 22, params: P438, addr: 0x55A7},
  };
  const hasLimits = id => !!id && [0x50, 0x60].includes(id[1] & 0xF0);

  function identify(id) {
    if (id[0] === 0xA5) return "438";
    return id[2] === 1 ? {0x03: "850", 0x33: "851", 0x04: "855"}[id[0]] || null : null;
  }
  const familyParams = (family, id) =>
    [...FAMILIES[family].params, ...(family === "851" && hasLimits(id) ? P851_LIMITS : [])];
  const decode = (family, cfg, id) =>
    Object.fromEntries(familyParams(family, id).map(p => [p.name, p.get(cfg)]));

  function check(p, v) {
    if (p.readonly) throw new Error(`${p.label} is read-only on this servo`);
    if (p.kind === "bool") return !!v;
    if (p.kind === "enum") {
      if (!p.options.some(o => o[0] === v)) throw new Error(`${p.label}: unknown choice ${v}`);
      return v;
    }
    if (p.kind === "text") {
      v = String(v).trim();
      if (!/^[\x20-\x7e]{1,8}$/.test(v)) throw new Error(`${p.label} must be 1-8 printable ASCII characters`);
      return v;
    }
    v = Number(v);
    if (!(v >= p.min && v <= p.max) || (p.kind === "int" && !Number.isInteger(v)))
      throw new Error(`${p.label} must be ${p.kind === "int" ? "a whole number " : ""}from ${p.min} to ${p.max}`);
    return v;
  }
  function apply(family, cfg, changes, id) {
    const out = Uint8Array.from(cfg), params = familyParams(family, id);
    for (const [name, v] of Object.entries(changes)) {
      const p = params.find(x => x.name === name);
      if (!p) throw new Error(`unknown parameter for a ${family}-series servo: ${name}`);
      p.put(out, check(p, v));
    }
    return out;
  }
  function configWarnings(family, cfg) {
    return family === "850" && !cfg.slice(0x1B, 0x3B).some(b => b) ? [
      "Config bytes 0x1b-0x3a are all zero. Versions of this tool before the full-length fix erased "
      + "them on every write (gain copies, flags, overload settings, date). Restore a backup from this "
      + "servo or an identical one before relying on it."] : [];
  }

  /* -- files --------------------------------------------------------- */

  function saveSvo(family, cfg) {
    if (family !== "851") return Uint8Array.from(cfg);
    const out = new Uint8Array(SVO_SIZE);
    out.set(cfg); out.set([0x56, 0x33], 0x5D);
    return out;
  }
  function loadConfig(data, family) {
    const len = FAMILIES[family].length, want = family === "851" ? SVO_SIZE : len;
    if (data.length !== want)
      throw new Error(`config file is ${data.length} bytes; a ${family}-series file is ${want}`);
    if (want === SVO_SIZE && (data[0x5D] === 0x56 && data[0x5E] === 0x33) !== (family === "851"))
      throw new Error(`this config file is not for a ${family}-series servo`);
    return data.slice(0, len);
  }

  /* -- device -------------------------------------------------------- *
   * exchange(frame, timeoutMs) sends one 64-byte frame (report ID      *
   * included) and resolves to the 64-byte reply.                       */
  class Device {
    constructor(exchange, {sleep = ms => new Promise(r => setTimeout(r, ms)), indicator = false,
                           random = n => crypto.getRandomValues(new Uint8Array(n))} = {}) {
      Object.assign(this, {exchange, sleep, indicator, random, id: null, family: null});
    }
    send(bytes, timeout = 1000) {
      const f = new Uint8Array(64);
      f.set(bytes);
      return this.exchange(f, timeout);
    }
    ok(rx) { return rx[1] !== 0 && rx[2] === 0; }
    addressed(cmd, addr, len, data = []) { return this.send([4, cmd, addr >> 8, addr & 0xFF, len, ...data]); }
    raw(cmd, data, timeout) { return this.send([4, cmd, data.length, ...data], timeout); }

    async readMem(cmd, addr, length) {
      const out = new Uint8Array(length);
      for (let o = 0; o < length; o += MAX_CHUNK) {
        const n = Math.min(MAX_CHUNK, length - o);
        let rx;
        // Status 2: the servo missed it. Anything else is final.
        for (let i = 0; i < 4 && (!rx || rx[2] === 2); i++) {
          await this.sleep(COMMAND_GAP);
          rx = await this.addressed(cmd, addr + o, n);
        }
        if (!this.ok(rx)) throw new Error(NO_SERVO);
        out.set(rx.slice(5, 5 + n), o);
      }
      return out;
    }
    async writeMem(cmd, addr, data) {
      for (let o = 0; o < data.length; o += MAX_CHUNK) {
        const chunk = data.slice(o, o + MAX_CHUNK);
        await this.sleep(COMMAND_GAP);
        if (!this.ok(await this.addressed(cmd, addr + o, chunk.length, chunk)))
          throw new Error(`write not acknowledged at offset 0x${pad(o.toString(16))} — reseat the servo, `
                          + "then read it before writing again");
      }
    }

    async connect(pollTimeout = 5000) {
      this.id = this.family = null;
      let state = await this.readMem(CMD.CONNECT, 0, 0x20);
      if (state[0] === 0) {
        await this.writeMem(CMD.INIT, 0x0100, state);
        state = await this.readMem(CMD.CONNECT, 0, 0x20);
      }
      if (state[0] !== 1) throw new Error("dongle is not ready — replug it");
      const deadline = Date.now() + pollTimeout;
      for (let n = 0; ; n++) {
        const rx = await this.addressed(CMD.POLL, 0, n % 2 ? 0xFE : 4).catch(() => null);
        if (rx && this.ok(rx) && rx.slice(5, 9).some(b => b)) {
          this.id = rx.slice(5, 9);
          this.family = identify(this.id);
          return;
        }
        if (n % 2 && Date.now() >= deadline) throw new Error(NO_SERVO);
        await this.sleep(150);
      }
    }
    require() {
      if (!this.id) throw new Error("not connected to a servo");
      if (!this.family) throw new Error(`unrecognised servo (ID ${hex(this.id)}) — its config layout is unknown, `
        + "so it will not be read as settings or written");
      return FAMILIES[this.family];
    }

    async readConfig(wait = 2000) {
      const fam = this.require();
      for (let waited = 0; ; waited += 500) {
        const cfg = await this.readMem(CMD.READ, fam.addr, fam.length);
        // a busy servo answers zeros and may become ready between two chunks
        let ready = true;
        for (let o = 0; o < cfg.length; o += MAX_CHUNK) ready &&= cfg.slice(o, o + MAX_CHUNK).some(b => b);
        if (ready) return cfg;
        if (waited >= wait) throw new Error("servo returns zeros instead of its config — it may still be saving. "
          + "Wait 20 s, disconnect, connect and read again");
        await this.sleep(500);
      }
    }
    async writeConfig(cfg, old) {
      const fam = this.require();
      if (cfg.length !== fam.length) throw new Error(`config must be ${fam.length} bytes, got ${cfg.length}`);
      if (!cfg.some(b => b)) throw new Error("refusing to write an all-zero config");
      let addr = 0, data = cfg, covered = cfg.length;
      if (this.family === "851") data = cfg.slice(0, covered = hasLimits(this.id) ? 0x1C : 0x18);
      if (this.family === "438") {
        const body = cfg.slice(0, covered = 21);
        addr = 0x55A9;
        data = Uint8Array.from([0xA9, ...body, body.reduce((a, b) => a + b, 0) & 0xFF]);
      }
      await this.writeMem(CMD.WRITE, addr, data);
      if (this.indicator) {
        const f = new Uint8Array(0x16);
        f.set([0x67, 0x14, 0x14, 3]);
        await this.raw(CMD.INDICATOR, f).catch(() => {});
      }
      await this.sleep(150);
      const after = await this.readConfig(20000), bad = [];
      for (let i = 0; i < covered; i++)
        if (cfg[i] !== old[i] && after[i] !== cfg[i]) bad.push("0x" + pad(i.toString(16)));
      if (bad.length) throw new Error("the servo did not keep the change at config offset " + bad.join(", "));
      return after;
    }

    async describe(cfg) {
      const fam = this.require();
      let firmware, name, date = "";
      if (this.family === "438") {
        const i = await this.readMem(CMD.READ, 0x55AA, 0x0D), d = i[8] << 8 | i[9];
        name = nameAt(i, 0);
        firmware = `V${pad(i[10])}${pad(i[11])}`;
        date = `${2000 + (d >> 9)}-${pad(d >> 5 & 15)}-${pad(d & 31)}`;
      } else {
        name = nameAt(cfg, fam.name);
        firmware = "V" + hex(this.id.slice(1)).replace(/ /g, "").toUpperCase();
        const [d, m, y] = cfg.slice(fam.date, fam.date + 3);
        if (m >= 1 && m <= 12 && d >= 1 && d <= 31) date = `${2000 + y}-${pad(m)}-${pad(d)}`;
      }
      return {
        family: this.family, servo_name: name, firmware, date, id: hex(this.id), block: hex(cfg),
        values: decode(this.family, cfg, this.id),
        schema: familyParams(this.family, this.id).map(({name, label, group, kind, min, max, step, unit, options, readonly}) =>
          ({name, label, group, kind, min, max, step, unit, options, readonly})),
        warnings: configWarnings(this.family, cfg),
      };
    }
    async readParams() { return this.describe(await this.readConfig()); }
    async writeParams(changes) {
      const old = await this.readConfig(), cfg = apply(this.family, old, changes, this.id);
      return this.describe(cfg.some((b, i) => b !== old[i]) ? await this.writeConfig(cfg, old) : old);
    }

    async restore(file) {
      const fam = this.require(), cfg = loadConfig(file, this.family), old = await this.readConfig();
      const [a, b] = fam.name === undefined ? ["", ""] : [nameAt(cfg, fam.name), nameAt(old, fam.name)];
      if (a !== b) throw new Error(`file is from ${a || "an unnamed servo"}, this servo is ${b || "unnamed"}`);
      return this.describe(cfg.some((x, i) => x !== old[i]) ? await this.writeConfig(cfg, old) : old);
    }
    async backup() { return saveSvo(this.family, await this.readConfig()); }

  }

  return {Device, FAMILIES, hex, identify, familyParams, decode, apply, saveSvo, loadConfig};
})();
if (typeof module !== "undefined") module.exports = Agfrc;
