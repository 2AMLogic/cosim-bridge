/* cosim.2amlogic.com interactive mixed-signal cosimulation boundary workbench.
 * Drives cosim_bridge_wasm.wasm inside workbench-worker.js and renders
 * time-aligned 4-state IEEE 1364 VCD digital lanes above continuous SPICE .raw
 * analog voltage and connect-module branch current waveforms.
 */
"use strict";

function fmtFloat(n, digits = 2) {
  return Number(n).toFixed(digits);
}

function capSci(coutFf) {
  const val = Number(coutFf) * 1e-15;
  return val.toExponential(2);
}

const PRESETS = {
  cmos_rc: {
    scenario: "cmos_rc",
    label: "cmos_rc",
    defaults: {
      vdd: 1.8,
      rout: 400,
      coutFf: 1200,
      trtfPs: 180,
      vilFrac: 0.33,
      vihFrac: 0.67,
      glitchPs: 20,
      xgracePs: 600
    },
    buildToml(p) {
      const rLow = Math.max(10, Math.round(p.rout * 0.875));
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.8));
      return `# Partition Manifest: CMOS L2E Trapezoidal Driver into RC Load + E2L Schmitt Receiver
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "core"
nominal_voltage = ${fmtFloat(p.vdd, 2)}
vdd_net = "VDD"
vss_net = "VSS"

[profiles.cmos_drv]
kind = "l2e"
v_low = 0.0
v_high = ${fmtFloat(p.vdd, 2)}
r_out_low = ${fmtFloat(rLow, 1)}
r_out_high = ${fmtFloat(p.rout, 1)}
r_off = 1.0e9
c_load = ${capSci(p.coutFf)}
t_rise = ${Math.round(p.trtfPs)}
t_fall = ${tFall}
x_policy = "mid_rail"

[profiles.schmitt_rx]
kind = "e2l"
v_il = { supply_relative = ${fmtFloat(p.vilFrac, 2)} }
v_ih = { supply_relative = ${fmtFloat(p.vihFrac, 2)} }
t_glitch = ${Math.round(p.glitchPs)}
t_x_grace = ${Math.round(p.xgracePs)}

[[bindings]]
digital_port = "dut.u_clk.drv"
direction = "l2e"
profile = "cmos_drv"
analog_node = "rc_node"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_rx.sense"
direction = "e2l"
profile = "schmitt_rx"
analog_node = "rc_node"
supply_domain = "core"
`;
    },
    buildJson(p) {
      const rLow = Math.max(10, Math.round(p.rout * 0.875));
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.8));
      return JSON.stringify(
        {
          timescale: "1ps",
          stop_time: 6000,
          supply_domains: [
            {
              name: "core",
              nominal_voltage: Number(p.vdd.toFixed(2)),
              vdd_net: "VDD",
              vss_net: "VSS"
            }
          ],
          profiles: {
            cmos_drv: {
              kind: "l2e",
              v_low: 0.0,
              v_high: Number(p.vdd.toFixed(2)),
              r_out_low: rLow,
              r_out_high: Math.round(p.rout),
              r_off: 1.0e9,
              c_load: Number(capSci(p.coutFf)),
              t_rise: Math.round(p.trtfPs),
              t_fall: tFall,
              x_policy: "mid_rail"
            },
            schmitt_rx: {
              kind: "e2l",
              v_il: { supply_relative: Number(p.vilFrac.toFixed(2)) },
              v_ih: { supply_relative: Number(p.vihFrac.toFixed(2)) },
              t_glitch: Math.round(p.glitchPs),
              t_x_grace: Math.round(p.xgracePs)
            }
          },
          bindings: [
            {
              digital_port: "dut.u_clk.drv",
              direction: "l2e",
              profile: "cmos_drv",
              analog_node: "rc_node",
              supply_domain: "core"
            },
            {
              digital_port: "dut.u_rx.sense",
              direction: "e2l",
              profile: "schmitt_rx",
              analog_node: "rc_node",
              supply_domain: "core"
            }
          ]
        },
        null,
        2
      );
    }
  },

  rail_ringing: {
    scenario: "rail_ringing",
    label: "rail_ringing",
    defaults: {
      vdd: 1.8,
      rout: 180,
      coutFf: 800,
      trtfPs: 120,
      vilFrac: 0.3,
      vihFrac: 0.7,
      glitchPs: 40,
      xgracePs: 320
    },
    buildToml(p) {
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.85));
      return `# Partition Manifest: Underdamped Rail Ringing + Crosstalk Spike vs E2L Hysteresis & Glitch Filter
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "core"
nominal_voltage = ${fmtFloat(p.vdd, 2)}
vdd_net = "VDD"
vss_net = "VSS"

[profiles.ring_tx]
kind = "l2e"
v_low = 0.0
v_high = ${fmtFloat(p.vdd, 2)}
r_out_low = ${fmtFloat(p.rout, 1)}
r_out_high = ${fmtFloat(p.rout, 1)}
r_off = 1.0e9
c_load = ${capSci(p.coutFf)}
t_rise = ${Math.round(p.trtfPs)}
t_fall = ${tFall}
x_policy = "mid_rail"

[profiles.hyst_rx]
kind = "e2l"
v_il = { supply_relative = ${fmtFloat(p.vilFrac, 2)} }
v_ih = { supply_relative = ${fmtFloat(p.vihFrac, 2)} }
t_glitch = ${Math.round(p.glitchPs)}
t_x_grace = ${Math.round(p.xgracePs)}

[[bindings]]
digital_port = "dut.u_tx.drv"
direction = "l2e"
profile = "ring_tx"
analog_node = "ring_bus"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_rx.clean"
direction = "e2l"
profile = "hyst_rx"
analog_node = "ring_bus"
supply_domain = "core"
`;
    },
    buildJson(p) {
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.85));
      return JSON.stringify(
        {
          timescale: "1ps",
          stop_time: 6000,
          supply_domains: [
            {
              name: "core",
              nominal_voltage: Number(p.vdd.toFixed(2)),
              vdd_net: "VDD",
              vss_net: "VSS"
            }
          ],
          profiles: {
            ring_tx: {
              kind: "l2e",
              v_low: 0.0,
              v_high: Number(p.vdd.toFixed(2)),
              r_out_low: Math.round(p.rout),
              r_out_high: Math.round(p.rout),
              r_off: 1.0e9,
              c_load: Number(capSci(p.coutFf)),
              t_rise: Math.round(p.trtfPs),
              t_fall: tFall,
              x_policy: "mid_rail"
            },
            hyst_rx: {
              kind: "e2l",
              v_il: { supply_relative: Number(p.vilFrac.toFixed(2)) },
              v_ih: { supply_relative: Number(p.vihFrac.toFixed(2)) },
              t_glitch: Math.round(p.glitchPs),
              t_x_grace: Math.round(p.xgracePs)
            }
          },
          bindings: [
            {
              digital_port: "dut.u_tx.drv",
              direction: "l2e",
              profile: "ring_tx",
              analog_node: "ring_bus",
              supply_domain: "core"
            },
            {
              digital_port: "dut.u_rx.clean",
              direction: "e2l",
              profile: "hyst_rx",
              analog_node: "ring_bus",
              supply_domain: "core"
            }
          ]
        },
        null,
        2
      );
    }
  },

  bidir_i2c: {
    scenario: "bidir_i2c",
    label: "bidir_i2c",
    defaults: {
      vdd: 3.3,
      rout: 65,
      coutFf: 600,
      trtfPs: 60,
      vilFrac: 0.3,
      vihFrac: 0.7,
      glitchPs: 30,
      xgracePs: 450
    },
    buildToml(p) {
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.7));
      return `# Partition Manifest: Bidirectional Open-Drain I2C/SMBus Pin with Pull-Up & Contention
timescale = "1ps"
stop_time = 8000

[[supply_domains]]
name = "io"
nominal_voltage = ${fmtFloat(p.vdd, 2)}
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.i2c_sda]
kind = "bidir"
mode = "open_drain"

[profiles.i2c_sda.driver]
v_low = 0.0
v_high = ${fmtFloat(p.vdd, 2)}
r_out_low = ${fmtFloat(p.rout, 1)}
r_out_high = ${fmtFloat(p.rout, 1)}
r_off = 1.0e9
c_load = ${capSci(p.coutFf)}
t_rise = ${Math.round(p.trtfPs)}
t_fall = ${tFall}
x_policy = "hold_previous"

[profiles.i2c_sda.receiver]
v_il = { supply_relative = ${fmtFloat(p.vilFrac, 2)} }
v_ih = { supply_relative = ${fmtFloat(p.vihFrac, 2)} }
t_glitch = ${Math.round(p.glitchPs)}
t_x_grace = ${Math.round(p.xgracePs)}

[[bindings]]
digital_port = "dut.u_i2c.sda"
direction = "bidir"
profile = "i2c_sda"
analog_node = "sda"
supply_domain = "io"
`;
    },
    buildJson(p) {
      const tFall = Math.max(0, Math.round(p.trtfPs * 0.7));
      return JSON.stringify(
        {
          timescale: "1ps",
          stop_time: 8000,
          supply_domains: [
            {
              name: "io",
              nominal_voltage: Number(p.vdd.toFixed(2)),
              vdd_net: "VDDIO",
              vss_net: "VSSIO"
            }
          ],
          profiles: {
            i2c_sda: {
              kind: "bidir",
              mode: "open_drain",
              driver: {
                v_low: 0.0,
                v_high: Number(p.vdd.toFixed(2)),
                r_out_low: Math.round(p.rout),
                r_out_high: Math.round(p.rout),
                r_off: 1.0e9,
                c_load: Number(capSci(p.coutFf)),
                t_rise: Math.round(p.trtfPs),
                t_fall: tFall,
                x_policy: "hold_previous"
              },
              receiver: {
                v_il: { supply_relative: Number(p.vilFrac.toFixed(2)) },
                v_ih: { supply_relative: Number(p.vihFrac.toFixed(2)) },
                t_glitch: Math.round(p.glitchPs),
                t_x_grace: Math.round(p.xgracePs)
              }
            }
          },
          bindings: [
            {
              digital_port: "dut.u_i2c.sda",
              direction: "bidir",
              profile: "i2c_sda",
              analog_node: "sda",
              supply_domain: "io"
            }
          ]
        },
        null,
        2
      );
    }
  },

  erc_mismatch: {
    scenario: "erc_mismatch",
    label: "erc_mismatch",
    defaults: {
      vdd: 1.2,
      rout: 120,
      coutFf: 500,
      trtfPs: 90,
      vilFrac: 0.3,
      vihFrac: 0.7,
      glitchPs: 25,
      xgracePs: 400
    },
    buildToml(p, repaired = false) {
      const vLowCore = repaired ? 0.0 : Number(p.vdd.toFixed(2));
      const vHighCore = repaired ? Number(p.vdd.toFixed(2)) : 0.0;
      const senseDomain = repaired ? "io" : "core";
      const trimBNode = repaired ? "vctrl_cal_b" : "vctrl_cal";
      const headerComment = repaired
        ? "# Repaired Dual-Supply Partition Manifest (1.2 V Core + 3.3 V I/O, ERC Clean)"
        : "# Intentional Mixed-Signal Boundary Bugs: (1) inverted L2E rails, (2) 3.3V receiver bound to 1.2V core, (3) two L2E drivers on vctrl_cal";
      return `${headerComment}
timescale = "1ps"
stop_time = 6000

[[supply_domains]]
name = "core"
nominal_voltage = ${fmtFloat(p.vdd, 2)}
vdd_net = "VDDCORE"
vss_net = "VSSCORE"

[[supply_domains]]
name = "io"
nominal_voltage = 3.30
vdd_net = "VDDIO"
vss_net = "VSSIO"

[profiles.pll_lock_drv]
kind = "l2e"
v_low = ${fmtFloat(vLowCore, 2)}
v_high = ${fmtFloat(vHighCore, 2)}
r_out_low = ${fmtFloat(p.rout, 1)}
r_out_high = ${fmtFloat(p.rout, 1)}
r_off = 1.0e9
c_load = ${capSci(p.coutFf)}
t_rise = ${Math.round(p.trtfPs)}
t_fall = ${Math.max(0, Math.round(p.trtfPs * 0.9))}
x_policy = "hold_previous"

[profiles.core_lock_rx]
kind = "e2l"
v_il = { supply_relative = ${fmtFloat(p.vilFrac, 2)} }
v_ih = { supply_relative = ${fmtFloat(p.vihFrac, 2)} }
t_glitch = ${Math.round(p.glitchPs)}
t_x_grace = ${Math.round(p.xgracePs)}

[profiles.io_ref_rx]
kind = "e2l"
v_il = { fixed = 0.90 }
v_ih = { supply_relative = 0.50 }
t_glitch = ${Math.round(p.glitchPs)}
t_x_grace = ${Math.round(p.xgracePs)}

[profiles.cal_trim_drv]
kind = "l2e"
v_low = 0.0
v_high = 3.30
r_out_low = 150.0
r_out_high = 150.0
r_off = 1.0e9
c_load = 6.00e-13
t_rise = 120
t_fall = 120

[[bindings]]
digital_port = "dut.u_pll.lock"
direction = "l2e"
profile = "pll_lock_drv"
analog_node = "pll_lock_net"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_pll.lock_mon"
direction = "e2l"
profile = "core_lock_rx"
analog_node = "pll_lock_net"
supply_domain = "core"

[[bindings]]
digital_port = "dut.u_io.sense_err"
direction = "e2l"
profile = "io_ref_rx"
analog_node = "vctrl_cal"
supply_domain = "${senseDomain}"

[[bindings]]
digital_port = "dut.u_cal.trim_a"
direction = "l2e"
profile = "cal_trim_drv"
analog_node = "vctrl_cal"
supply_domain = "io"

[[bindings]]
digital_port = "dut.u_cal.trim_b"
direction = "l2e"
profile = "cal_trim_drv"
analog_node = "${trimBNode}"
supply_domain = "io"
`;
    },
    buildJson(p, repaired = false) {
      const vLowCore = repaired ? 0.0 : Number(p.vdd.toFixed(2));
      const vHighCore = repaired ? Number(p.vdd.toFixed(2)) : 0.0;
      const senseDomain = repaired ? "io" : "core";
      const trimBNode = repaired ? "vctrl_cal_b" : "vctrl_cal";
      return JSON.stringify(
        {
          timescale: "1ps",
          stop_time: 6000,
          supply_domains: [
            {
              name: "core",
              nominal_voltage: Number(p.vdd.toFixed(2)),
              vdd_net: "VDDCORE",
              vss_net: "VSSCORE"
            },
            {
              name: "io",
              nominal_voltage: 3.3,
              vdd_net: "VDDIO",
              vss_net: "VSSIO"
            }
          ],
          profiles: {
            pll_lock_drv: {
              kind: "l2e",
              v_low: vLowCore,
              v_high: vHighCore,
              r_out_low: Math.round(p.rout),
              r_out_high: Math.round(p.rout),
              r_off: 1.0e9,
              c_load: Number(capSci(p.coutFf)),
              t_rise: Math.round(p.trtfPs),
              t_fall: Math.max(0, Math.round(p.trtfPs * 0.9)),
              x_policy: "hold_previous"
            },
            core_lock_rx: {
              kind: "e2l",
              v_il: { supply_relative: Number(p.vilFrac.toFixed(2)) },
              v_ih: { supply_relative: Number(p.vihFrac.toFixed(2)) },
              t_glitch: Math.round(p.glitchPs),
              t_x_grace: Math.round(p.xgracePs)
            },
            io_ref_rx: {
              kind: "e2l",
              v_il: { fixed: 0.9 },
              v_ih: { supply_relative: 0.5 },
              t_glitch: Math.round(p.glitchPs),
              t_x_grace: Math.round(p.xgracePs)
            },
            cal_trim_drv: {
              kind: "l2e",
              v_low: 0.0,
              v_high: 3.3,
              r_out_low: 150.0,
              r_out_high: 150.0,
              r_off: 1.0e9,
              c_load: 6.0e-13,
              t_rise: 120,
              t_fall: 120
            }
          },
          bindings: [
            {
              digital_port: "dut.u_pll.lock",
              direction: "l2e",
              profile: "pll_lock_drv",
              analog_node: "pll_lock_net",
              supply_domain: "core"
            },
            {
              digital_port: "dut.u_pll.lock_mon",
              direction: "e2l",
              profile: "core_lock_rx",
              analog_node: "pll_lock_net",
              supply_domain: "core"
            },
            {
              digital_port: "dut.u_io.sense_err",
              direction: "e2l",
              profile: "io_ref_rx",
              analog_node: "vctrl_cal",
              supply_domain: senseDomain
            },
            {
              digital_port: "dut.u_cal.trim_a",
              direction: "l2e",
              profile: "cal_trim_drv",
              analog_node: "vctrl_cal",
              supply_domain: "io"
            },
            {
              digital_port: "dut.u_cal.trim_b",
              direction: "l2e",
              profile: "cal_trim_drv",
              analog_node: trimBNode,
              supply_domain: "io"
            }
          ]
        },
        null,
        2
      );
    }
  }
};

const state = {
  presetKey: "cmos_rc",
  manifestFormat: "toml",
  manifestText: "",
  ercRepaired: false,
  speculative: true,
  params: { ...PRESETS.cmos_rc.defaults },
  activeTab: "manifest",
  selectedNodeIdx: 0,
  lastResponse: null,
  lastWallMs: 0,
  wasmBytes: 0,
  worker: null,
  reqCounter: 0,
  inFlightId: null,
  queuedPayload: null,
  scopeGeometry: null
};

const dom = {};

function bindDom() {
  dom.engineStatus = document.getElementById("engine-status");
  dom.statusText = document.getElementById("status-text");
  dom.statusMeta = document.getElementById("status-meta");
  dom.presetGrid = document.getElementById("preset-grid");
  dom.rcTauReadout = document.getElementById("rc-tau-readout");
  dom.domainsBadge = document.getElementById("domains-badge");

  dom.ctrlVdd = document.getElementById("ctrl-vdd");
  dom.ctrlRout = document.getElementById("ctrl-rout");
  dom.ctrlCout = document.getElementById("ctrl-cout");
  dom.ctrlTrtf = document.getElementById("ctrl-trtf");
  dom.ctrlVil = document.getElementById("ctrl-vil");
  dom.ctrlVih = document.getElementById("ctrl-vih");
  dom.ctrlGlitch = document.getElementById("ctrl-glitch");
  dom.ctrlXgrace = document.getElementById("ctrl-xgrace");
  dom.ctrlSpeculative = document.getElementById("ctrl-speculative");

  dom.valVdd = document.getElementById("val-vdd");
  dom.valRout = document.getElementById("val-rout");
  dom.valCout = document.getElementById("val-cout");
  dom.valTrtf = document.getElementById("val-trtf");
  dom.valVil = document.getElementById("val-vil");
  dom.valVih = document.getElementById("val-vih");
  dom.valGlitch = document.getElementById("val-glitch");
  dom.valXgrace = document.getElementById("val-xgrace");
  dom.resetPresetBtn = document.getElementById("reset-preset-btn");

  dom.errorBanner = document.getElementById("error-banner");
  dom.ercPanel = document.getElementById("erc-panel");
  dom.ercSchemaBadge = document.getElementById("erc-schema-badge");
  dom.ercTbody = document.getElementById("erc-tbody");
  dom.repairErcBtn = document.getElementById("repair-erc-btn");

  dom.kpiErcCard = document.getElementById("kpi-erc-card");
  dom.kpiErcStatus = document.getElementById("kpi-erc-status");
  dom.kpiHorizon = document.getElementById("kpi-horizon");
  dom.kpiCrossings = document.getElementById("kpi-crossings");
  dom.kpiRollbacks = document.getElementById("kpi-rollbacks");
  dom.kpiTraces = document.getElementById("kpi-traces");

  dom.nodeTabs = document.getElementById("node-tabs");
  dom.scopeSvg = document.getElementById("scope-svg");
  dom.cursorReadout = document.getElementById("cursor-readout");
  dom.cursorTime = document.getElementById("cursor-time");

  dom.tabBtns = Array.from(document.querySelectorAll(".tab-btn"));
  dom.fmtTomlBtn = document.getElementById("fmt-toml-btn");
  dom.fmtJsonBtn = document.getElementById("fmt-json-btn");
  dom.downloadBtn = document.getElementById("download-artifact-btn");
  dom.copyBtn = document.getElementById("copy-artifact-btn");
  dom.runManifestBtn = document.getElementById("run-manifest-btn");
  dom.editor = document.getElementById("workbench-editor");
  dom.editorHint = document.getElementById("editor-hint");
  dom.wasmSizeReadout = document.getElementById("wasm-size-readout");
}

function escapeHtml(s) {
  return String(s)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function escapeXml(s) {
  return escapeHtml(s).replace(/'/g, "&apos;");
}

function fmtTimePsFromFs(fs) {
  if (!Number.isFinite(fs)) return "--";
  const ps = fs / 1000.0;
  return Number.isInteger(Math.round(ps * 10) / 10)
    ? `${ps.toFixed(1)} ps`
    : `${ps.toFixed(3)} ps`;
}

function setStatus(kind, text, metaText) {
  dom.engineStatus.setAttribute("data-state", kind);
  dom.statusText.textContent = text;
  if (metaText !== undefined) {
    dom.statusMeta.textContent = metaText;
  }
}

function syncSpeculativeChip() {
  dom.ctrlSpeculative.classList.toggle("active", state.speculative);
  dom.ctrlSpeculative.setAttribute("aria-pressed", state.speculative ? "true" : "false");
  dom.ctrlSpeculative.textContent = state.speculative
    ? "Speculative Rollback: ON"
    : "Speculative Rollback: OFF";
}

function updateParamLabels() {
  const p = state.params;
  dom.valVdd.textContent = `${p.vdd.toFixed(2)} V`;
  dom.valRout.textContent = `${Math.round(p.rout)} \u03A9`;
  dom.valCout.textContent = `${Math.round(p.coutFf)} fF`;
  dom.valTrtf.textContent = `${Math.round(p.trtfPs)} ps`;
  dom.valVil.textContent = `${(p.vilFrac * p.vdd).toFixed(2)} V`;
  dom.valVih.textContent = `${(p.vihFrac * p.vdd).toFixed(2)} V`;
  dom.valGlitch.textContent = `${Math.round(p.glitchPs)} ps`;
  dom.valXgrace.textContent = `${Math.round(p.xgracePs)} ps`;

  if (state.presetKey === "bidir_i2c") {
    const tauFallPs = ((p.rout * 520) / (p.rout + 520)) * (p.coutFf + 100) * 1e-3;
    const tauRisePs = 520 * (p.coutFf + 100) * 1e-3;
    dom.rcTauReadout.textContent = `tau fall ${tauFallPs.toFixed(0)} ps · pull-up ${tauRisePs.toFixed(0)} ps`;
  } else {
    const tauPs = p.rout * p.coutFf * 1e-3;
    dom.rcTauReadout.textContent = `RC tau: ${tauPs.toFixed(1)} ps`;
  }
}

function syncSlidersFromParams() {
  const p = state.params;
  dom.ctrlVdd.value = String(p.vdd);
  dom.ctrlRout.value = String(p.rout);
  dom.ctrlCout.value = String(p.coutFf);
  dom.ctrlTrtf.value = String(p.trtfPs);
  dom.ctrlVil.value = String(p.vilFrac);
  dom.ctrlVih.value = String(p.vihFrac);
  dom.ctrlGlitch.value = String(p.glitchPs);
  dom.ctrlXgrace.value = String(p.xgracePs);
  syncSpeculativeChip();
  updateParamLabels();
}

function generateManifestFromState() {
  const preset = PRESETS[state.presetKey];
  if (state.manifestFormat === "json") {
    return preset.buildJson(state.params, state.ercRepaired);
  }
  return preset.buildToml(state.params, state.ercRepaired);
}

function currentTabBuffer() {
  if (state.activeTab === "manifest") {
    return state.manifestText;
  }
  const resp = state.lastResponse;
  if (!resp) return "// Waiting for cosim_bridge_wasm output...";
  if (state.activeTab === "erc_json") {
    return JSON.stringify(resp.erc_report, null, 2);
  }
  if (!resp.simulation) {
    return `// No trace artifact emitted while status = "${resp.status}".\n// Resolve manifest ERC diagnostics to emit trace.vcd and trace.raw.`;
  }
  if (state.activeTab === "vcd") return resp.simulation.artifacts.vcd;
  if (state.activeTab === "raw") return resp.simulation.artifacts.raw_ascii;
  return "";
}

function currentDownloadMeta() {
  switch (state.activeTab) {
    case "manifest":
      return {
        filename: state.manifestFormat === "json" ? "manifest.json" : "manifest.toml",
        mime: state.manifestFormat === "json" ? "application/json" : "application/toml"
      };
    case "vcd":
      return {
        filename: "trace.vcd",
        mime: "text/plain"
      };
    case "raw":
      return {
        filename: "trace.raw",
        mime: "text/plain"
      };
    case "erc_json":
      return {
        filename: "erc-diagnostics.json",
        mime: "application/json"
      };
    default:
      return { filename: "artifact.txt", mime: "text/plain" };
  }
}

function syncEditorView() {
  const editable = state.activeTab === "manifest";
  dom.editor.readOnly = !editable;
  dom.editor.value = currentTabBuffer();
  const meta = currentDownloadMeta();

  const manifestTabBtn = dom.tabBtns.find((b) => b.dataset.tab === "manifest");
  if (manifestTabBtn) {
    manifestTabBtn.textContent = state.manifestFormat.toUpperCase();
  }

  dom.fmtTomlBtn.classList.toggle("active", state.manifestFormat === "toml");
  dom.fmtJsonBtn.classList.toggle("active", state.manifestFormat === "json");

  if (editable) {
    dom.editorHint.textContent = `Editing ${meta.filename} · Cmd/Ctrl+Enter to simulate`;
  } else {
    dom.editorHint.textContent = `Read-only ${meta.filename} from cosim_bridge::trace`;
  }
}

function flushManifestEditorIfActive() {
  if (state.activeTab === "manifest") {
    state.manifestText = dom.editor.value;
  }
}

function loadPreset(presetKey) {
  const preset = PRESETS[presetKey];
  if (!preset) return;
  state.presetKey = presetKey;
  state.ercRepaired = false;
  state.selectedNodeIdx = 0;
  state.params = { ...preset.defaults };

  for (const btn of dom.presetGrid.querySelectorAll(".preset-pill")) {
    btn.classList.toggle("active", btn.dataset.preset === presetKey);
  }

  syncSlidersFromParams();
  state.manifestText = generateManifestFromState();
  syncEditorView();
  requestSimulation();
}

function buildWorkerPayload() {
  const preset = PRESETS[state.presetKey];
  return {
    manifest_format: state.manifestFormat,
    manifest_text: state.manifestText,
    scenario: preset ? preset.scenario : "custom",
    speculative: state.speculative,
    vcd_timescale: "1fs",
    plant: {}
  };
}

function requestSimulation() {
  if (!state.worker) return;
  const payload = buildWorkerPayload();
  if (state.inFlightId !== null) {
    state.queuedPayload = payload;
    return;
  }
  dispatchPayload(payload);
}

function dispatchPayload(payload) {
  const id = ++state.reqCounter;
  state.inFlightId = id;
  state.worker.postMessage({ id, type: "simulate", payload });
}

function initWorker() {
  setStatus("loading", "WASM · LOADING", "");
  const worker = new Worker("./assets/workbench-worker.js");
  state.worker = worker;

  worker.onmessage = (ev) => {
    const msg = ev.data || {};
    if (msg.type === "ready") {
      state.wasmBytes = msg.wasmBytes || 0;
      const kb = (state.wasmBytes / 1024).toFixed(0);
      dom.wasmSizeReadout.textContent = `cosim_bridge_wasm.wasm (${kb} KB)`;
      setStatus("ready", "WASM · READY", `${kb} KB`);
      requestSimulation();
      return;
    }

    if (msg.id === state.inFlightId) {
      state.inFlightId = null;
      if (state.queuedPayload) {
        const next = state.queuedPayload;
        state.queuedPayload = null;
        dispatchPayload(next);
      }
    }

    if (msg.type === "result") {
      state.lastResponse = msg.response;
      state.lastWallMs = msg.wallMs || 0;
      if (msg.wasmBytes) state.wasmBytes = msg.wasmBytes;
      setStatus("ready", "WASM · READY", `${state.lastWallMs.toFixed(1)} ms`);
      dom.errorBanner.hidden = true;
      renderAll(msg.response);
      return;
    }

    if (msg.type === "error") {
      setStatus("error", "WASM · FAULT", "");
      dom.errorBanner.textContent = `[cosim-bridge-wasm] ${msg.error}`;
      dom.errorBanner.hidden = false;
    }
  };

  worker.onerror = (err) => {
    setStatus("error", "WORKER · ERROR", "");
    dom.errorBanner.textContent = `[worker] ${err.message || "failed to initialize WASM worker"}`;
    dom.errorBanner.hidden = false;
  };

  worker.postMessage({ id: 0, type: "init" });
}

function renderAll(resp) {
  renderErcAndFaults(resp);
  renderKpis(resp);
  renderNodeTabs(resp);
  renderOscilloscope(resp);
  if (state.activeTab !== "manifest") {
    syncEditorView();
  }
}

function renderErcAndFaults(resp) {
  if (resp.status === "runtime_fault" && resp.runtime_error) {
    dom.errorBanner.textContent = `[runtime boundary fault] ${resp.runtime_error}`;
    dom.errorBanner.hidden = false;
  } else {
    dom.errorBanner.hidden = true;
  }

  const erc = resp.erc_report;
  if (resp.status === "erc_failed" && erc && erc.total > 0) {
    dom.ercPanel.hidden = false;
    const truncNote = erc.truncated ? ` (showing ${erc.diagnostics.length} of ${erc.total})` : "";
    dom.ercSchemaBadge.textContent = `${erc.schema} · ${erc.total} violation${erc.total === 1 ? "" : "s"}${truncNote}`;
    dom.ercTbody.innerHTML = (erc.diagnostics || [])
      .map(
        (d) => `<tr>
          <td><span class="erc-code-pill">${escapeHtml(d.code)}</span></td>
          <td class="mono val-orange">${escapeHtml(d.path || "(root)")}</td>
          <td class="wrap-cell">${escapeHtml(d.message)}</td>
        </tr>`
      )
      .join("");
  } else {
    dom.ercPanel.hidden = true;
    dom.ercTbody.innerHTML = "";
  }
}

function renderKpis(resp) {
  if (resp.status !== "ok" || !resp.simulation) {
    dom.kpiErcCard.setAttribute("data-alert", "violated");
    dom.kpiErcStatus.className = "readout-val val-violated";
    const total = resp.erc_report && resp.erc_report.total ? resp.erc_report.total : 1;
    dom.kpiErcStatus.textContent =
      resp.status === "erc_failed" ? `VIOLATED (${total})` : "FAULT";
    dom.domainsBadge.textContent = "ERC gated";
    dom.kpiHorizon.textContent = "HALTED";
    dom.kpiCrossings.textContent = "--";
    dom.kpiRollbacks.className = "readout-val";
    dom.kpiRollbacks.textContent = "--";
    dom.kpiTraces.textContent = "NOT EMITTED";
    return;
  }

  const sim = resp.simulation;
  const ts = sim.trace_summary;
  const coord = sim.coordinator;

  dom.kpiErcCard.setAttribute("data-alert", "met");
  dom.kpiErcStatus.className = "readout-val val-met";
  dom.kpiErcStatus.textContent = "CLEAN";
  dom.domainsBadge.textContent = sim.supply_domains
    .map((d) => `${d.name} ${d.nominal_voltage.toFixed(2)}V`)
    .join(" · ");

  dom.kpiHorizon.textContent = `${fmtTimePsFromFs(coord.final_fs)} (${coord.commits} commits)`;
  dom.kpiCrossings.textContent = `${coord.crossings} (${ts.breakpoint_count} BP)`;
  dom.kpiRollbacks.className =
    ts.rollback_count > 0 ? "readout-val val-met" : "readout-val";
  dom.kpiRollbacks.textContent = `${ts.rollback_count} (${ts.step_count} steps)`;
  dom.kpiTraces.textContent = `${ts.signal_count} VCD · ${ts.point_count} .raw pts`;
}

function renderNodeTabs(resp) {
  if (!resp.simulation || !resp.simulation.analog_nodes.length) {
    dom.nodeTabs.innerHTML = `<span class="tag-pill accent-red">no active node</span>`;
    return;
  }
  const nodes = resp.simulation.analog_nodes;
  if (state.selectedNodeIdx >= nodes.length) {
    state.selectedNodeIdx = 0;
  }
  dom.nodeTabs.innerHTML = nodes
    .map((n, idx) => {
      const active = idx === state.selectedNodeIdx ? " active" : "";
      return `<button type="button" class="node-tab-btn${active}" data-node-idx="${idx}">${escapeHtml(
        n.name
      )} (${n.v_dd.toFixed(2)}V)</button>`;
    })
    .join("");

  for (const btn of dom.nodeTabs.querySelectorAll(".node-tab-btn")) {
    btn.addEventListener("click", () => {
      state.selectedNodeIdx = Number(btn.dataset.nodeIdx) || 0;
      renderNodeTabs(state.lastResponse);
      renderOscilloscope(state.lastResponse);
    });
  }
}

function wrapPlainWords(text, maxChars) {
  const rawWords = String(text || "").trim().split(/\s+/).filter(Boolean);
  if (!rawWords.length) return [""];
  const words = [];
  for (const w of rawWords) {
    if (w.length <= maxChars) {
      words.push(w);
    } else {
      for (let i = 0; i < w.length; i += maxChars) {
        words.push(w.slice(i, i + maxChars));
      }
    }
  }
  const out = [];
  let cur = words[0];
  for (let i = 1; i < words.length; i++) {
    const w = words[i];
    if (cur.length + 1 + w.length <= maxChars) {
      cur += " " + w;
    } else {
      out.push(cur);
      cur = w;
    }
  }
  out.push(cur);
  return out;
}

function distPointToSegSq(px, py, x1, y1, x2, y2) {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= 1e-9) {
    const ex = px - x1;
    const ey = py - y1;
    return ex * ex + ey * ey;
  }
  const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / lenSq));
  const cx = x1 + t * dx;
  const cy = y1 + t * dy;
  const ox = px - cx;
  const oy = py - cy;
  return ox * ox + oy * oy;
}

function segsIntersect(ax, ay, bx, by, cx, cy, dx, dy) {
  const ccw = (p1x, p1y, p2x, p2y, p3x, p3y) =>
    (p3y - p1y) * (p2x - p1x) - (p2y - p1y) * (p3x - p1x);
  const d1 = ccw(cx, cy, dx, dy, ax, ay);
  const d2 = ccw(cx, cy, dx, dy, bx, by);
  const d3 = ccw(ax, ay, bx, by, cx, cy);
  const d4 = ccw(ax, ay, bx, by, dx, dy);
  return (
    ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) &&
    ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))
  );
}

function distSegToRect(x1, y1, x2, y2, rx0, ry0, rx1, ry1) {
  if (
    (x1 >= rx0 && x1 <= rx1 && y1 >= ry0 && y1 <= ry1) ||
    (x2 >= rx0 && x2 <= rx1 && y2 >= ry0 && y2 <= ry1)
  ) {
    return 0;
  }
  if (Math.max(x1, x2) < rx0 - 60 || Math.min(x1, x2) > rx1 + 60) {
    const dx = x1 < rx0 ? rx0 - Math.max(x1, x2) : Math.min(x1, x2) - rx1;
    const dy =
      Math.max(y1, y2) < ry0
        ? ry0 - Math.max(y1, y2)
        : Math.min(y1, y2) > ry1
        ? Math.min(y1, y2) - ry1
        : 0;
    return Math.hypot(Math.max(0, dx), Math.max(0, dy));
  }
  if (
    segsIntersect(x1, y1, x2, y2, rx0, ry0, rx1, ry0) ||
    segsIntersect(x1, y1, x2, y2, rx1, ry0, rx1, ry1) ||
    segsIntersect(x1, y1, x2, y2, rx1, ry1, rx0, ry1) ||
    segsIntersect(x1, y1, x2, y2, rx0, ry1, rx0, ry0)
  ) {
    return 0;
  }
  const dPointRectSq = (px, py) => {
    const dx = px < rx0 ? rx0 - px : px > rx1 ? px - rx1 : 0;
    const dy = py < ry0 ? ry0 - py : py > ry1 ? py - ry1 : 0;
    return dx * dx + dy * dy;
  };
  const minSq = Math.min(
    dPointRectSq(x1, y1),
    dPointRectSq(x2, y2),
    distPointToSegSq(rx0, ry0, x1, y1, x2, y2),
    distPointToSegSq(rx1, ry0, x1, y1, x2, y2),
    distPointToSegSq(rx1, ry1, x1, y1, x2, y2),
    distPointToSegSq(rx0, ry1, x1, y1, x2, y2)
  );
  return Math.sqrt(minSq);
}

function renderOscilloscope(resp) {
  const W = 1030;
  const LEFT = 196;
  const RIGHT = 1008;
  const PLOT_W = RIGHT - LEFT;

  if (resp.status !== "ok" || !resp.simulation || !resp.simulation.analog_nodes.length) {
    state.scopeGeometry = null;
    const diags = (resp.erc_report && resp.erc_report.diagnostics) || [];
    const lines = [];
    let curY = 124;
    const MAX_LINE_CHARS = 114;
    const CONT_LINE_CHARS = 110;

    for (const d of diags.slice(0, 4)) {
      const pathStr = d.path || "<root>";
      const prefixLen = d.code.length + 2 + 1 + pathStr.length + 1;
      const firstCap = Math.max(24, MAX_LINE_CHARS - prefixLen - 1);
      const words = String(d.message || "").trim().split(/\s+/).filter(Boolean);
      let firstMsg = "";
      let idx = 0;
      while (idx < words.length) {
        const w = words[idx];
        const nextLen = firstMsg ? firstMsg.length + 1 + w.length : w.length;
        if (nextLen <= firstCap || (!firstMsg && idx === 0)) {
          firstMsg = firstMsg ? `${firstMsg} ${w.slice(0, firstCap)}` : w.slice(0, firstCap);
          if (w.length > firstCap) {
            words[idx] = w.slice(firstCap);
            break;
          }
          idx += 1;
        } else {
          break;
        }
      }

      lines.push(
        `<text x="48" y="${curY}" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11.5">` +
          `<tspan fill="#ff4d4d" font-weight="700">[${escapeXml(d.code)}]</tspan>` +
          `<tspan fill="#ffa028"> ${escapeXml(pathStr)}:</tspan>` +
          `<tspan fill="#8d97a5"> ${escapeXml(firstMsg)}</tspan>` +
        `</text>`
      );

      if (idx < words.length) {
        const restLines = wrapPlainWords(words.slice(idx).join(" "), CONT_LINE_CHARS);
        for (const rl of restLines) {
          curY += 17;
          lines.push(
            `<text x="66" y="${curY}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11.5">${escapeXml(
              rl
            )}</text>`
          );
        }
      }
      curY += 25;
    }

    if (resp.status === "runtime_fault" && resp.runtime_error) {
      for (const rl of wrapPlainWords(resp.runtime_error, MAX_LINE_CHARS)) {
        lines.push(
          `<text x="48" y="${curY}" fill="#ff4d4d" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11.5">${escapeXml(
            rl
          )}</text>`
        );
        curY += 18;
      }
      curY += 10;
    }

    const footerY = Math.max(268, curY + 18);
    const H = footerY + 42;
    dom.scopeSvg.setAttribute("viewBox", `0 0 ${W} ${H}`);

    dom.scopeSvg.innerHTML = `
      <rect x="20" y="20" width="${W - 40}" height="${H - 40}" fill="#10141b" stroke="#ff4d4d" stroke-width="1.4" />
      <rect x="21" y="21" width="${W - 42}" height="36" fill="rgb(255 77 77 / 0.09)" />
      <line x1="20" y1="57" x2="${W - 20}" y2="57" stroke="rgb(255 77 77 / 0.45)" stroke-width="1" />
      <text x="38" y="44" fill="#ff4d4d" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12" font-weight="700" letter-spacing="1">
        OSCILLOSCOPE STANDBY :: ${resp.status === "erc_failed" ? "MANIFEST ELECTRICAL-RULE CHECK REJECTED BOUNDARY" : "BOUNDARY RUNTIME FAULT"}
      </text>
      <text x="48" y="92" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12">
        cosim_bridge::manifest halted execution before Coordinator startup:
      </text>
      ${lines.join("")}
      <text x="48" y="${footerY}" fill="#3ee0e8" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11.5">
        Click "Auto-Repair ERC &amp; Simulate" above or edit the manifest on the left to resume waveform capture.
      </text>
    `;
    dom.cursorReadout.textContent =
      "Simulation gated by cosim_bridge::manifest electrical-rule validator.";
    dom.cursorTime.textContent = "ERC HALTED";
    return;
  }

  const sim = resp.simulation;
  const stopFs = Math.max(1, sim.stop_time_fs);
  const lanes = sim.digital_lanes;
  const node = sim.analog_nodes[state.selectedNodeIdx] || sim.analog_nodes[0];

  const TOP_PAD = 20;
  const LANE_H = 34;
  const LANE_GAP = 6;
  const digStartY = TOP_PAD + 16;
  const digTotalH = lanes.length * (LANE_H + LANE_GAP);

  const analogHeaderY = digStartY + digTotalH + 14;
  const bpStripY = analogHeaderY + 15;
  const vTopY = bpStripY + 13;
  const vHeight = 208;
  const vBotY = vTopY + vHeight;

  const iTopY = vBotY + 24;
  const iHeight = 64;
  const iBotY = iTopY + iHeight;
  const axisY = iBotY + 17;
  const totalH = axisY + 18;

  dom.scopeSvg.setAttribute("viewBox", `0 0 ${W} ${totalH}`);

  const xOf = (fs) => LEFT + (Math.min(stopFs, Math.max(0, fs)) / stopFs) * PLOT_W;

  let minV = Math.min(0.0, node.v_ss);
  let maxV = node.v_dd;
  for (const v of node.v_node) {
    if (v < minV) minV = v;
    if (v > maxV) maxV = v;
  }
  const spanV = Math.max(0.2, maxV - minV);
  const vPadLow = Math.max(0.08 * spanV, 0.06);
  const vPadHigh = Math.max(0.1 * spanV, 0.08);
  const yMinV = minV - vPadLow;
  const yMaxV = maxV + vPadHigh;
  const yOfV = (v) => vBotY - ((v - yMinV) / (yMaxV - yMinV)) * vHeight;

  let maxAbsI = 0.05;
  for (const cur of node.i_drv_ma) {
    const a = Math.abs(cur);
    if (a > maxAbsI) maxAbsI = a;
  }
  maxAbsI *= 1.15;
  const yOfI = (ma) => iTopY + iHeight / 2 - (ma / maxAbsI) * (iHeight / 2);

  const parts = [];

  parts.push(`<defs>
    <pattern id="x-hatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
      <rect width="8" height="8" fill="rgb(255 77 77 / 0.16)" />
      <line x1="0" y1="0" x2="0" y2="8" stroke="rgb(255 77 77 / 0.65)" stroke-width="2" />
    </pattern>
  </defs>`);

  parts.push(
    `<text x="12" y="${TOP_PAD + 4}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">4-STATE DIGITAL VCD</text>`
  );
  parts.push(
    `<text x="${LEFT}" y="${TOP_PAD + 4}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">t = 0 .. ${fmtTimePsFromFs(
      stopFs
    )} ($timescale ${escapeXml(sim.trace_summary.vcd_timescale)})</text>`
  );

  const stopPs = Math.round(stopFs / 1000);
  const majorCount =
    stopPs > 0 && stopPs % 1000 === 0 && stopPs / 1000 >= 4 && stopPs / 1000 <= 10
      ? stopPs / 1000
      : stopPs % 8 === 0
      ? 8
      : stopPs % 6 === 0
      ? 6
      : 5;
  for (let i = 0; i <= majorCount; i++) {
    const fs = (stopFs * i) / majorCount;
    const gx = xOf(fs).toFixed(1);
    parts.push(
      `<line x1="${gx}" y1="${digStartY - 4}" x2="${gx}" y2="${iBotY}" stroke="#232a36" stroke-width="1" />`
    );
    parts.push(
      `<line x1="${gx}" y1="${iBotY}" x2="${gx}" y2="${iBotY + 5}" stroke="#8d97a5" stroke-width="1" />`
    );
    const anchor = i === 0 ? "start" : i === majorCount ? "end" : "middle";
    parts.push(
      `<text x="${gx}" y="${axisY}" text-anchor="${anchor}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10.5">${fmtTimePsFromFs(
        fs
      )}</text>`
    );
  }

  parts.push(
    `<line x1="${LEFT}" y1="${TOP_PAD - 4}" x2="${LEFT}" y2="${iBotY}" stroke="#232a36" stroke-width="1.2" />`
  );
  parts.push(
    `<line x1="${RIGHT}" y1="${TOP_PAD - 4}" x2="${RIGHT}" y2="${iBotY}" stroke="#232a36" stroke-width="1" />`
  );

  let primaryObsBottomY = digStartY + digTotalH;

  lanes.forEach((lane, idx) => {
    const y0 = digStartY + idx * (LANE_H + LANE_GAP);
    const yHigh = y0 + 5;
    const yLow = y0 + LANE_H - 5;
    const yMid = (yHigh + yLow) / 2;

    if (lane.role === "e2l_in" || lane.role === "bidir_obs") {
      primaryObsBottomY = yLow;
    }

    parts.push(
      `<rect x="${LEFT}" y="${y0}" width="${PLOT_W}" height="${LANE_H}" fill="rgb(16 20 27 / 0.65)" stroke="#232a36" stroke-width="0.8" />`
    );

    const roleMeta = {
      l2e_out: { tag: "L2E", color: "#ffa028" },
      bidir_intent: { tag: "DRV", color: "#ffa028" },
      e2l_in: { tag: "E2L", color: "#3ee0e8" },
      bidir_obs: { tag: "OBS", color: "#3ee0e8" },
      internal: { tag: "PRB", color: "#8d97a5" }
    }[lane.role] || { tag: "SIG", color: "#8d97a5" };

    parts.push(
      `<rect x="12" y="${y0 + 8}" width="30" height="16" fill="#0b0e13" stroke="${roleMeta.color}" stroke-width="0.9" />`
    );
    parts.push(
      `<text x="27" y="${y0 + 19.5}" text-anchor="middle" fill="${roleMeta.color}" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5" font-weight="700">${roleMeta.tag}</text>`
    );

    const dispName =
      lane.width > 1 ? `${lane.name}[${lane.width - 1}:0]` : lane.name;
    const trimmedName =
      dispName.length > 19 ? `\u2026${dispName.slice(-18)}` : dispName;
    parts.push(
      `<text x="48" y="${y0 + 20.5}" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11">${escapeXml(
        trimmedName
      )}</text>`
    );

    const trs = lane.transitions.length
      ? lane.transitions
      : [{ tick_fs: 0, state: "X" }];

    for (let k = 0; k < trs.length; k++) {
      const cur = trs[k];
      const nextTick = k + 1 < trs.length ? trs[k + 1].tick_fs : stopFs;
      if (nextTick < cur.tick_fs) continue;
      const xStart = xOf(cur.tick_fs);
      const xEnd = xOf(nextTick);
      const segW = Math.max(0, xEnd - xStart);

      if (lane.width === 1) {
        const st = cur.state;
        if (st === "1") {
          parts.push(
            `<rect x="${xStart.toFixed(2)}" y="${yHigh}" width="${segW.toFixed(2)}" height="${
              yLow - yHigh
            }" fill="rgb(255 160 40 / 0.12)" />`
          );
          parts.push(
            `<line x1="${xStart.toFixed(2)}" y1="${yHigh}" x2="${xEnd.toFixed(
              2
            )}" y2="${yHigh}" stroke="#ffa028" stroke-width="2" />`
          );
        } else if (st === "0") {
          parts.push(
            `<line x1="${xStart.toFixed(2)}" y1="${yLow}" x2="${xEnd.toFixed(
              2
            )}" y2="${yLow}" stroke="#3ee0e8" stroke-width="1.9" />`
          );
        } else if (st === "X") {
          parts.push(
            `<rect x="${xStart.toFixed(2)}" y="${yHigh}" width="${segW.toFixed(2)}" height="${
              yLow - yHigh
            }" fill="url(#x-hatch)" stroke="#ff4d4d" stroke-width="1.2" />`
          );
          if (segW >= 18) {
            parts.push(
              `<text x="${(xStart + segW / 2).toFixed(1)}" y="${(yMid + 3.5).toFixed(
                1
              )}" text-anchor="middle" fill="#ff4d4d" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10.5" font-weight="700">X</text>`
            );
          }
        } else {
          parts.push(
            `<line x1="${xStart.toFixed(2)}" y1="${yMid}" x2="${xEnd.toFixed(
              2
            )}" y2="${yMid}" stroke="#2aa8b0" stroke-width="1.8" stroke-dasharray="5 3" />`
          );
          if (segW >= 18) {
            parts.push(
              `<text x="${(xStart + segW / 2).toFixed(1)}" y="${(yMid - 4).toFixed(
                1
              )}" text-anchor="middle" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5" font-weight="700">Z</text>`
            );
          }
        }

        if (k > 0) {
          const prevSt = trs[k - 1].state;
          if (prevSt !== st) {
            const yOfState = (s) =>
              s === "1" ? yHigh : s === "0" ? yLow : yMid;
            const edgeColor =
              st === "X" || prevSt === "X"
                ? "#ff4d4d"
                : st === "1"
                ? "#ffa028"
                : "#3ee0e8";
            const yA =
              st === "X" || prevSt === "X" ? yHigh : yOfState(prevSt);
            const yB = st === "X" || prevSt === "X" ? yLow : yOfState(st);
            parts.push(
              `<line x1="${xStart.toFixed(2)}" y1="${yA}" x2="${xStart.toFixed(
                2
              )}" y2="${yB}" stroke="${edgeColor}" stroke-width="1.8" />`
            );
          }
        }
      } else {
        const hasX = cur.state.includes("X");
        const stroke = hasX ? "#ff4d4d" : "#3ee0e8";
        const fill = hasX
          ? "rgb(255 77 77 / 0.14)"
          : "rgb(62 224 232 / 0.08)";
        const bevel = Math.min(4, segW / 2);
        const x0 = xStart;
        const x1 = xEnd;
        const poly = [
          `${x0.toFixed(1)},${yMid.toFixed(1)}`,
          `${(x0 + bevel).toFixed(1)},${yHigh.toFixed(1)}`,
          `${(x1 - bevel).toFixed(1)},${yHigh.toFixed(1)}`,
          `${x1.toFixed(1)},${yMid.toFixed(1)}`,
          `${(x1 - bevel).toFixed(1)},${yLow.toFixed(1)}`,
          `${(x0 + bevel).toFixed(1)},${yLow.toFixed(1)}`
        ].join(" ");
        parts.push(
          `<polygon points="${poly}" fill="${fill}" stroke="${stroke}" stroke-width="1.3" />`
        );
        if (segW >= 32) {
          parts.push(
            `<text x="${(x0 + segW / 2).toFixed(1)}" y="${(yMid + 3.5).toFixed(
              1
            )}" text-anchor="middle" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">b${escapeXml(
              cur.state
            )}</text>`
          );
        }
      }
    }
  });

  parts.push(
    `<text x="12" y="${analogHeaderY}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">ANALOG NODE V(t)</text>`
  );
  const pullInfo =
    node.r_pull_ohm !== null
      ? ` · Rpull ${Math.round(node.r_pull_ohm)}\u03A9`
      : "";
  parts.push(
    `<text x="${LEFT}" y="${analogHeaderY}" fill="#ffa028" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10.5" font-weight="700">v(${escapeXml(
      node.name
    )}) · domain ${escapeXml(node.supply_domain)} (${node.v_dd.toFixed(
      2
    )} V) · Ctotal ${(node.c_total_f * 1e15).toFixed(0)} fF${escapeXml(
      pullInfo
    )}</text>`
  );

  parts.push(
    `<text x="12" y="${bpStripY + 4}" fill="#cc7d1a" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">Breakpoints</text>`
  );
  parts.push(
    `<line x1="${LEFT}" y1="${bpStripY}" x2="${RIGHT}" y2="${bpStripY}" stroke="#232a36" stroke-width="1" />`
  );

  parts.push(
    `<rect x="${LEFT}" y="${vTopY}" width="${PLOT_W}" height="${vHeight}" fill="#0b0e13" stroke="#232a36" stroke-width="1" />`
  );

  const yVdd = yOfV(node.v_dd);
  const yVss = yOfV(0.0);
  parts.push(
    `<line x1="${LEFT}" y1="${yVdd.toFixed(1)}" x2="${RIGHT}" y2="${yVdd.toFixed(
      1
    )}" stroke="#232a36" stroke-width="1" />`
  );
  parts.push(
    `<text x="${LEFT - 8}" y="${(yVdd + 3.5).toFixed(
      1
    )}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">VDD ${node.v_dd.toFixed(
      2
    )}V</text>`
  );

  parts.push(
    `<line x1="${LEFT}" y1="${yVss.toFixed(1)}" x2="${RIGHT}" y2="${yVss.toFixed(
      1
    )}" stroke="#232a36" stroke-width="1" />`
  );
  parts.push(
    `<text x="${LEFT - 8}" y="${(yVss + 3.5).toFixed(
      1
    )}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">VSS 0.00V</text>`
  );

  if (node.v_il !== null && node.v_ih !== null) {
    const yVih = yOfV(node.v_ih);
    const yVil = yOfV(node.v_il);
    const bandTop = Math.min(yVih, yVil);
    const bandH = Math.abs(yVil - yVih);

    parts.push(
      `<rect x="${LEFT}" y="${bandTop.toFixed(1)}" width="${PLOT_W}" height="${bandH.toFixed(
        1
      )}" fill="rgb(255 160 40 / 0.065)" />`
    );
    parts.push(
      `<line x1="${LEFT}" y1="${yVih.toFixed(1)}" x2="${RIGHT}" y2="${yVih.toFixed(
        1
      )}" stroke="#cc7d1a" stroke-width="1.15" stroke-dasharray="6 4" />`
    );
    parts.push(
      `<line x1="${LEFT}" y1="${yVil.toFixed(1)}" x2="${RIGHT}" y2="${yVil.toFixed(
        1
      )}" stroke="#2aa8b0" stroke-width="1.15" stroke-dasharray="6 4" />`
    );

    parts.push(
      `<text x="${LEFT - 8}" y="${(yVih + 3.5).toFixed(
        1
      )}" text-anchor="end" fill="#ffa028" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">Vih ${node.v_ih.toFixed(
        2
      )}V</text>`
    );
    parts.push(
      `<text x="${LEFT - 8}" y="${(yVil + 3.5).toFixed(
        1
      )}" text-anchor="end" fill="#3ee0e8" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">Vil ${node.v_il.toFixed(
        2
      )}V</text>`
    );
  }

  for (const bpFs of node.breakpoints_fs) {
    if (bpFs > stopFs) continue;
    const bx = xOf(bpFs);
    parts.push(
      `<line x1="${bx.toFixed(1)}" y1="${bpStripY + 4}" x2="${bx.toFixed(
        1
      )}" y2="${vBotY}" stroke="rgb(255 160 40 / 0.16)" stroke-width="1" stroke-dasharray="2 3" />`
    );
    const d = 4.2;
    parts.push(
      `<polygon points="${bx.toFixed(1)},${(bpStripY - d).toFixed(1)} ${(bx + d).toFixed(
        1
      )},${bpStripY.toFixed(1)} ${bx.toFixed(1)},${(bpStripY + d).toFixed(1)} ${(
        bx - d
      ).toFixed(1)},${bpStripY.toFixed(1)}" fill="#ffa028" />`
    );
  }

  for (const cr of node.crossings) {
    const cx = xOf(cr.tick_fs);
    const cy = yOfV(cr.voltage);
    parts.push(
      `<line x1="${cx.toFixed(1)}" y1="${primaryObsBottomY}" x2="${cx.toFixed(
        1
      )}" y2="${cy.toFixed(
        1
      )}" stroke="rgb(62 224 232 / 0.35)" stroke-width="1.1" stroke-dasharray="3 3" />`
    );
  }

  if (node.ticks_fs.length > 1) {
    const vthPts = node.ticks_fs
      .map((t, i) => `${xOf(t).toFixed(1)},${yOfV(node.v_drv[i]).toFixed(1)}`)
      .join(" ");
    parts.push(
      `<polyline points="${vthPts}" fill="none" stroke="#3ee0e8" stroke-width="1.35" stroke-dasharray="5 3" opacity="0.72" />`
    );

    const vNodePts = node.ticks_fs
      .map((t, i) => `${xOf(t).toFixed(1)},${yOfV(node.v_node[i]).toFixed(1)}`)
      .join(" ");
    parts.push(
      `<polyline points="${vNodePts}" fill="none" stroke="#ffa028" stroke-width="2.2" />`
    );
  }

  for (const cr of node.crossings) {
    const cx = xOf(cr.tick_fs);
    const cy = yOfV(cr.voltage);
    parts.push(
      `<circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(
        1
      )}" r="3.8" fill="#0b0e13" stroke="#3ee0e8" stroke-width="2" />`
    );
  }

  if (node.v_il !== null && node.v_ih !== null) {
    const yVih = yOfV(node.v_ih);
    const yVil = yOfV(node.v_il);
    const bandTop = Math.min(yVih, yVil);
    const bandBot = Math.max(yVih, yVil);
    const bandH = bandBot - bandTop;
    const labelW = 152;

    const segs = [];
    for (let i = 0; i + 1 < node.ticks_fs.length; i++) {
      const sx0 = xOf(node.ticks_fs[i]);
      const sx1 = xOf(node.ticks_fs[i + 1]);
      segs.push([sx0, yOfV(node.v_node[i]), sx1, yOfV(node.v_node[i + 1])]);
      segs.push([sx0, yOfV(node.v_drv[i]), sx1, yOfV(node.v_drv[i + 1])]);
    }
    const circles = node.crossings.map((cr) => [
      xOf(cr.tick_fs),
      yOfV(cr.voltage)
    ]);
    const guideXs = [
      ...node.crossings.map((cr) => xOf(cr.tick_fs)),
      ...node.breakpoints_fs
        .filter((bp) => bp <= stopFs)
        .map((bp) => xOf(bp))
    ];

    const candYs =
      bandH >= 32
        ? [
            { y: bandTop + 13.5, bias: 1.0 },
            { y: bandBot - 5.5, bias: 1.0 },
            { y: bandTop + bandH / 2 + 3.5, bias: 0.0 }
          ]
        : [{ y: bandTop + bandH / 2 + 3.5, bias: 0.0 }];

    const minXLeft = LEFT + 10;
    const maxXLeft = Math.max(minXLeft, RIGHT - 10 - labelW);
    const xSteps = 28;
    let bestX = maxXLeft;
    let bestY = candYs[0].y;
    let bestScore = -Infinity;

    for (let s = xSteps; s >= 0; s--) {
      const xLeft = minXLeft + ((maxXLeft - minXLeft) * s) / xSteps;
      const rx0 = xLeft - 5;
      const rx1 = xLeft + labelW + 5;
      let guideHits = 0;
      for (const gx of guideXs) {
        if (gx >= rx0 && gx <= rx1) guideHits += 1;
      }

      for (const cyObj of candYs) {
        const ry0 = cyObj.y - 9.5;
        const ry1 = cyObj.y + 3.0;
        let minClear = 80;
        for (const seg of segs) {
          const d = distSegToRect(
            seg[0],
            seg[1],
            seg[2],
            seg[3],
            rx0,
            ry0,
            rx1,
            ry1
          );
          if (d < minClear) {
            minClear = d;
            if (minClear <= 0) break;
          }
        }
        if (minClear > 0) {
          for (const c of circles) {
            const dx = c[0] < rx0 ? rx0 - c[0] : c[0] > rx1 ? c[0] - rx1 : 0;
            const dy = c[1] < ry0 ? ry0 - c[1] : c[1] > ry1 ? c[1] - ry1 : 0;
            const cd = Math.max(0, Math.hypot(dx, dy) - 5.5);
            if (cd < minClear) minClear = cd;
          }
        }
        const cappedClear = Math.min(minClear, 26) + minClear * 0.05;
        const edgePref = s === xSteps || s === 0 ? 0.6 : 0;
        const score =
          cappedClear - guideHits * 3.2 + cyObj.bias + edgePref;
        if (score > bestScore) {
          bestScore = score;
          bestX = xLeft;
          bestY = cyObj.y;
        }
      }
    }

    parts.push(
      `<text x="${bestX.toFixed(1)}" y="${bestY.toFixed(
        1
      )}" fill="#cc7d1a" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5" paint-order="stroke" stroke="#0b0e13" stroke-width="3.5" stroke-linejoin="round">HYSTERESIS / X-GRACE BAND</text>`
    );
  }

  parts.push(
    `<text x="12" y="${iTopY - 6}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">BRANCH I(t)</text>`
  );
  parts.push(
    `<text x="${LEFT}" y="${iTopY - 6}" fill="#3ee0e8" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">i_drv(${escapeXml(
      node.name
    )}) [mA]</text>`
  );
  parts.push(
    `<rect x="${LEFT}" y="${iTopY}" width="${PLOT_W}" height="${iHeight}" fill="#0b0e13" stroke="#232a36" stroke-width="1" />`
  );
  const yZeroI = yOfI(0.0);
  parts.push(
    `<line x1="${LEFT}" y1="${yZeroI.toFixed(1)}" x2="${RIGHT}" y2="${yZeroI.toFixed(
      1
    )}" stroke="#232a36" stroke-width="1" />`
  );
  parts.push(
    `<text x="${LEFT - 8}" y="${(iTopY + 10).toFixed(
      1
    )}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">+${maxAbsI.toFixed(
      2
    )}mA</text>`
  );
  parts.push(
    `<text x="${LEFT - 8}" y="${(yZeroI + 3).toFixed(
      1
    )}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">0.00mA</text>`
  );
  parts.push(
    `<text x="${LEFT - 8}" y="${(iBotY - 2).toFixed(
      1
    )}" text-anchor="end" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">-${maxAbsI.toFixed(
      2
    )}mA</text>`
  );

  if (node.ticks_fs.length > 1) {
    const iPts = node.ticks_fs
      .map((t, i) => `${xOf(t).toFixed(1)},${yOfI(node.i_drv_ma[i]).toFixed(1)}`)
      .join(" ");
    const xFirst = xOf(node.ticks_fs[0]).toFixed(1);
    const xLast = xOf(node.ticks_fs[node.ticks_fs.length - 1]).toFixed(1);
    parts.push(
      `<polygon points="${xFirst},${yZeroI.toFixed(1)} ${iPts} ${xLast},${yZeroI.toFixed(
        1
      )}" fill="rgb(62 224 232 / 0.09)" />`
    );
    parts.push(
      `<polyline points="${iPts}" fill="none" stroke="#3ee0e8" stroke-width="1.5" />`
    );
  }

  parts.push(`<g id="scope-cursor-group" visibility="hidden" pointer-events="none">
    <line id="scope-cursor-line" x1="${LEFT}" y1="${digStartY - 4}" x2="${LEFT}" y2="${iBotY}" stroke="#c6cdd6" stroke-width="1" stroke-dasharray="3 2" />
    <circle id="scope-cursor-vdot" cx="${LEFT}" cy="${yVss.toFixed(1)}" r="4" fill="#ffa028" stroke="#0b0e13" stroke-width="1.4" />
    <circle id="scope-cursor-idot" cx="${LEFT}" cy="${yZeroI.toFixed(1)}" r="3.2" fill="#3ee0e8" stroke="#0b0e13" stroke-width="1.2" />
  </g>`);

  dom.scopeSvg.innerHTML = parts.join("");

  state.scopeGeometry = {
    W,
    totalH,
    LEFT,
    RIGHT,
    PLOT_W,
    stopFs,
    node,
    lanes,
    yOfV,
    yOfI
  };

  dom.cursorReadout.textContent = `${lanes.length} VCD lanes + v(${node.name}) across ${node.ticks_fs.length} SPICE .raw points (${node.breakpoints_fs.length} BP, ${node.crossings.length} crossings). Hover to probe.`;
  dom.cursorTime.textContent = `0 .. ${fmtTimePsFromFs(stopFs)}`;
}

function sampleDigitalAt(lane, tickFs) {
  const trs = lane.transitions;
  if (!trs || !trs.length) return "X";
  let lo = 0;
  let hi = trs.length - 1;
  let ans = trs[0].state;
  while (lo <= hi) {
    const mid = (lo + hi) >> 1;
    if (trs[mid].tick_fs <= tickFs) {
      ans = trs[mid].state;
      lo = mid + 1;
    } else {
      hi = mid - 1;
    }
  }
  return ans;
}

function sampleAnalogIndex(ticks, tickFs) {
  if (!ticks.length) return 0;
  let lo = 0;
  let hi = ticks.length - 1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (ticks[mid] < tickFs) lo = mid + 1;
    else hi = mid;
  }
  if (lo > 0 && Math.abs(ticks[lo - 1] - tickFs) < Math.abs(ticks[lo] - tickFs)) {
    return lo - 1;
  }
  return lo;
}

function setupScopeHover() {
  dom.scopeSvg.addEventListener("mousemove", (ev) => {
    const g = state.scopeGeometry;
    if (!g) return;
    const rect = dom.scopeSvg.getBoundingClientRect();
    if (!rect.width) return;
    const svgX = ((ev.clientX - rect.left) / rect.width) * g.W;
    if (svgX < g.LEFT || svgX > g.RIGHT) return;

    const frac = (svgX - g.LEFT) / g.PLOT_W;
    const tickFs = Math.round(frac * g.stopFs);
    const idx = sampleAnalogIndex(g.node.ticks_fs, tickFs);
    const snapTick = g.node.ticks_fs[idx] ?? tickFs;
    const vVal = g.node.v_node[idx] ?? 0;
    const vTh = g.node.v_drv[idx] ?? 0;
    const iMa = g.node.i_drv_ma[idx] ?? 0;

    const cursorGroup = document.getElementById("scope-cursor-group");
    const cursorLine = document.getElementById("scope-cursor-line");
    const vDot = document.getElementById("scope-cursor-vdot");
    const iDot = document.getElementById("scope-cursor-idot");
    if (cursorGroup && cursorLine && vDot && iDot) {
      const cx = (g.LEFT + (snapTick / g.stopFs) * g.PLOT_W).toFixed(1);
      cursorGroup.setAttribute("visibility", "visible");
      cursorLine.setAttribute("x1", cx);
      cursorLine.setAttribute("x2", cx);
      vDot.setAttribute("cx", cx);
      vDot.setAttribute("cy", g.yOfV(vVal).toFixed(1));
      iDot.setAttribute("cx", cx);
      iDot.setAttribute("cy", g.yOfI(iMa).toFixed(1));
    }

    let regionTag = "";
    if (g.node.v_il !== null && g.node.v_ih !== null) {
      if (vVal >= g.node.v_ih) regionTag = " [HIGH >= Vih]";
      else if (vVal <= g.node.v_il) regionTag = " [LOW <= Vil]";
      else regionTag = " [HYSTERESIS]";
    }

    const digSummary = g.lanes
      .map((l) => {
        const shortName = l.name.split(".").slice(-2).join(".");
        const val = sampleDigitalAt(l, snapTick);
        return `${shortName}=${l.width > 1 ? `b${val}` : val}`;
      })
      .join(" · ");

    dom.cursorReadout.textContent = `v(${g.node.name})=${vVal.toFixed(
      3
    )}V${regionTag} · v_th=${vTh.toFixed(2)}V · i_drv=${iMa.toFixed(
      3
    )}mA | ${digSummary}`;
    dom.cursorTime.textContent = `t = ${(snapTick / 1000).toFixed(2)} ps (${snapTick} fs)`;
  });

  dom.scopeSvg.addEventListener("mouseleave", () => {
    const cursorGroup = document.getElementById("scope-cursor-group");
    if (cursorGroup) cursorGroup.setAttribute("visibility", "hidden");
  });
}

function switchTab(nextTab) {
  flushManifestEditorIfActive();
  state.activeTab = nextTab;
  for (const btn of dom.tabBtns) {
    const active = btn.dataset.tab === nextTab;
    btn.classList.toggle("active", active);
    btn.setAttribute("aria-selected", active ? "true" : "false");
  }
  syncEditorView();
}

function repairActiveErcAndSimulate() {
  if (state.presetKey === "erc_mismatch") {
    state.ercRepaired = true;
  }
  if (state.params.vilFrac >= state.params.vihFrac) {
    state.params.vilFrac = 0.3;
    state.params.vihFrac = 0.7;
    syncSlidersFromParams();
  }
  state.manifestText = generateManifestFromState();
  syncEditorView();
  requestSimulation();
}

function downloadActiveBuffer() {
  flushManifestEditorIfActive();
  const content = currentTabBuffer();
  const meta = currentDownloadMeta();
  const blob = new Blob([content], { type: `${meta.mime};charset=utf-8` });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = meta.filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  URL.revokeObjectURL(url);
}

function setupEvents() {
  for (const btn of dom.presetGrid.querySelectorAll(".preset-pill")) {
    btn.addEventListener("click", () => {
      loadPreset(btn.dataset.preset);
    });
  }

  const onParamInput = () => {
    state.params.vdd = parseFloat(dom.ctrlVdd.value);
    state.params.rout = parseFloat(dom.ctrlRout.value);
    state.params.coutFf = parseFloat(dom.ctrlCout.value);
    state.params.trtfPs = parseFloat(dom.ctrlTrtf.value);
    state.params.vilFrac = parseFloat(dom.ctrlVil.value);
    state.params.vihFrac = parseFloat(dom.ctrlVih.value);
    state.params.glitchPs = parseFloat(dom.ctrlGlitch.value);
    state.params.xgracePs = parseFloat(dom.ctrlXgrace.value);
    updateParamLabels();
    state.manifestText = generateManifestFromState();
    if (state.activeTab === "manifest") {
      dom.editor.value = state.manifestText;
    }
    requestSimulation();
  };

  for (const slider of [
    dom.ctrlVdd,
    dom.ctrlRout,
    dom.ctrlCout,
    dom.ctrlTrtf,
    dom.ctrlVil,
    dom.ctrlVih,
    dom.ctrlGlitch,
    dom.ctrlXgrace
  ]) {
    slider.addEventListener("input", onParamInput);
  }

  dom.ctrlSpeculative.addEventListener("click", () => {
    state.speculative = !state.speculative;
    syncSpeculativeChip();
    requestSimulation();
  });

  dom.resetPresetBtn.addEventListener("click", () => {
    loadPreset(state.presetKey);
  });

  dom.repairErcBtn.addEventListener("click", () => {
    repairActiveErcAndSimulate();
  });

  for (const btn of dom.tabBtns) {
    btn.addEventListener("click", () => {
      switchTab(btn.dataset.tab);
    });
  }

  dom.fmtTomlBtn.addEventListener("click", () => {
    if (state.manifestFormat === "toml") return;
    state.manifestFormat = "toml";
    state.manifestText = generateManifestFromState();
    state.activeTab = "manifest";
    for (const btn of dom.tabBtns) {
      const active = btn.dataset.tab === "manifest";
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", active ? "true" : "false");
    }
    syncEditorView();
    requestSimulation();
  });

  dom.fmtJsonBtn.addEventListener("click", () => {
    if (state.manifestFormat === "json") return;
    state.manifestFormat = "json";
    state.manifestText = generateManifestFromState();
    state.activeTab = "manifest";
    for (const btn of dom.tabBtns) {
      const active = btn.dataset.tab === "manifest";
      btn.classList.toggle("active", active);
      btn.setAttribute("aria-selected", active ? "true" : "false");
    }
    syncEditorView();
    requestSimulation();
  });

  dom.runManifestBtn.addEventListener("click", () => {
    flushManifestEditorIfActive();
    requestSimulation();
  });

  dom.editor.addEventListener("keydown", (e) => {
    if ((e.metaKey || e.ctrlKey) && e.key === "Enter") {
      e.preventDefault();
      flushManifestEditorIfActive();
      requestSimulation();
    }
  });

  dom.downloadBtn.addEventListener("click", () => {
    downloadActiveBuffer();
  });

  dom.copyBtn.addEventListener("click", async () => {
    flushManifestEditorIfActive();
    try {
      await navigator.clipboard.writeText(currentTabBuffer());
      const orig = dom.copyBtn.textContent;
      dom.copyBtn.textContent = "Copied";
      setTimeout(() => {
        dom.copyBtn.textContent = orig;
      }, 1100);
    } catch (_) {
      // Clipboard blocked in non-secure context; ignore quietly.
    }
  });

  setupScopeHover();
}

document.addEventListener("DOMContentLoaded", () => {
  bindDom();
  setupEvents();
  loadPreset("cmos_rc");
  initWorker();
});
