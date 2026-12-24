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
    noteHtml:
      "<strong>Scenario 1 (CMOS L2E + E2L):</strong> <code class=\"mono\">dut.u_clk.drv</code> drives trapezoidal Thevenin voltage/conductance ramps into <code class=\"mono\">rc_node</code>, registering exact ramp-corner breakpoints while <code class=\"mono\">dut.u_rx.sense</code> slices crossings with Schmitt hysteresis. Try raising <code class=\"mono\">Rout</code> or <code class=\"mono\">Cout</code> until slow RC slews trip <code class=\"mono\">t_x_grace -&gt; X</code>.",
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
    noteHtml:
      "<strong>Scenario 2 (Noisy Rail Ringing &amp; Glitch/X Filter):</strong> Underdamped step ringing at 600..1500 ps stays inside <code class=\"mono\">(Vil, Vih)</code> without chatter; a 22 ps crosstalk spike at 3150 ps is rejected by <code class=\"mono\">t_glitch = 40 ps</code> (lower <code class=\"mono\">t_glitch &le; 18 ps</code> to watch it punch through!); and a mid-rail <code class=\"mono\">X</code> drive at 4000 ps expires <code class=\"mono\">t_x_grace</code> into <code class=\"mono\">X</code>.",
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
    noteHtml:
      "<strong>Scenario 3 (Open-Drain I&sup2;C Bidir):</strong> <code class=\"mono\">dut.u_i2c.sda</code> shares <code class=\"mono\">sda</code> with a 520 &Omega; pull-up to <code class=\"mono\">VDDIO</code>. Controller <code class=\"mono\">1</code> releases the NMOS stage (passive RC rise); at 3900 ps a peripheral pulls <code class=\"mono\">sda</code> low for ACK (<code class=\"mono\">sda.obs = 0</code> while <code class=\"mono\">sda.drv = 1</code>, zero self-echo), followed by mid-rail contention -&gt; <code class=\"mono\">X</code> at 5100 ps.",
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
    noteHtml:
      "<strong>Scenario 4 (Manifest ERC Catch):</strong> Dual-domain (<code class=\"mono\">core</code> 1.2 V + <code class=\"mono\">io</code> 3.3 V) manifest containing three classic mixed-signal integration bugs caught in one pass by <code class=\"mono\">cosim_bridge::manifest</code>. Click <strong>Auto-Repair ERC Mismatches &amp; Simulate</strong> or edit the manifest directly.",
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
        ? "# Repaired Dual-Supply Partition Manifest (1.2 V Core + 3.3 V I/O — ERC Clean)"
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
  dom.activePresetBadge = document.getElementById("active-preset-badge");
  dom.presetGrid = document.getElementById("preset-grid");
  dom.scenarioNotes = document.getElementById("scenario-notes");
  dom.rcTauReadout = document.getElementById("rc-tau-readout");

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
  dom.kpiDomains = document.getElementById("kpi-domains");
  dom.kpiHorizon = document.getElementById("kpi-horizon");
  dom.kpiCommits = document.getElementById("kpi-commits");
  dom.kpiCrossings = document.getElementById("kpi-crossings");
  dom.kpiBreakpoints = document.getElementById("kpi-breakpoints");
  dom.kpiRollbacks = document.getElementById("kpi-rollbacks");
  dom.kpiSteps = document.getElementById("kpi-steps");
  dom.kpiVcd = document.getElementById("kpi-vcd");
  dom.kpiVcdSub = document.getElementById("kpi-vcd-sub");
  dom.kpiRaw = document.getElementById("kpi-raw");
  dom.kpiSha = document.getElementById("kpi-sha");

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

  dom.bindingsPanel = document.getElementById("bindings-panel");
  dom.bindingsCountBadge = document.getElementById("bindings-count-badge");
  dom.bindingsTbody = document.getElementById("bindings-tbody");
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

function updateParamLabels() {
  const p = state.params;
  dom.valVdd.textContent = `${p.vdd.toFixed(2)} V`;
  dom.valRout.textContent = `${Math.round(p.rout)} \u03A9`;
  dom.valCout.textContent = `${Math.round(p.coutFf)} fF`;
  dom.valTrtf.textContent = `${Math.round(p.trtfPs)} ps`;
  dom.valVil.textContent = `${p.vilFrac.toFixed(2)} (${(p.vilFrac * p.vdd).toFixed(2)} V)`;
  dom.valVih.textContent = `${p.vihFrac.toFixed(2)} (${(p.vihFrac * p.vdd).toFixed(2)} V)`;
  dom.valGlitch.textContent = `${Math.round(p.glitchPs)} ps`;
  dom.valXgrace.textContent = `${Math.round(p.xgracePs)} ps`;

  if (state.presetKey === "bidir_i2c") {
    const tauFallPs = ((p.rout * 520) / (p.rout + 520)) * (p.coutFf + 100) * 1e-3;
    const tauRisePs = 520 * (p.coutFf + 100) * 1e-3;
    dom.rcTauReadout.textContent = `tau fall ${tauFallPs.toFixed(0)} ps / pull-up ${tauRisePs.toFixed(0)} ps`;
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
  dom.ctrlSpeculative.checked = state.speculative;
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
    return `// No trace artifact emitted while status = "${resp.status}".\n// Resolve manifest ERC diagnostics or runtime fault to emit trace.vcd, trace.raw, and summary.json.`;
  }
  if (state.activeTab === "vcd") return resp.simulation.artifacts.vcd;
  if (state.activeTab === "raw") return resp.simulation.artifacts.raw_ascii;
  if (state.activeTab === "summary") return resp.simulation.artifacts.summary_json;
  return "";
}

function currentDownloadMeta() {
  switch (state.activeTab) {
    case "manifest":
      return {
        filename: state.manifestFormat === "json" ? "manifest.json" : "manifest.toml",
        mime: state.manifestFormat === "json" ? "application/json" : "application/toml",
        label: state.manifestFormat === "json" ? "Download manifest.json" : "Download manifest.toml"
      };
    case "vcd":
      return {
        filename: "trace.vcd",
        mime: "text/plain",
        label: "Download trace.vcd"
      };
    case "raw":
      return {
        filename: "trace.raw",
        mime: "text/plain",
        label: "Download trace.raw"
      };
    case "summary":
      return {
        filename: "summary.json",
        mime: "application/json",
        label: "Download summary.json"
      };
    case "erc_json":
      return {
        filename: "erc-diagnostics.json",
        mime: "application/json",
        label: "Download erc-diagnostics.json"
      };
    default:
      return { filename: "artifact.txt", mime: "text/plain", label: "Download File" };
  }
}

function syncEditorView() {
  const editable = state.activeTab === "manifest";
  dom.editor.readOnly = !editable;
  dom.editor.value = currentTabBuffer();
  const meta = currentDownloadMeta();
  dom.downloadBtn.textContent = meta.label;

  dom.fmtTomlBtn.classList.toggle("active", state.manifestFormat === "toml");
  dom.fmtJsonBtn.classList.toggle("active", state.manifestFormat === "json");

  if (editable) {
    const fmtUpper = state.manifestFormat.toUpperCase();
    dom.editorHint.textContent = `Editing ${fmtUpper} partition manifest. Press Cmd/Ctrl+Enter or click Validate & Simulate to run cosim_bridge::manifest + Coordinator.`;
  } else {
    dom.editorHint.textContent = `Inspecting emitted ${meta.filename} from cosim_bridge::trace (read-only). Switch to Partition Manifest tab to edit inputs.`;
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

  for (const btn of dom.presetGrid.querySelectorAll(".preset-btn")) {
    btn.classList.toggle("active", btn.dataset.preset === presetKey);
  }
  dom.activePresetBadge.textContent = `preset: ${preset.label}`;
  dom.scenarioNotes.innerHTML = preset.noteHtml;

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
  setStatus("loading", "LOADING WASM", "");
  const worker = new Worker("./assets/workbench-worker.js");
  state.worker = worker;

  worker.onmessage = (ev) => {
    const msg = ev.data || {};
    if (msg.type === "ready") {
      state.wasmBytes = msg.wasmBytes || 0;
      const kb = (state.wasmBytes / 1024).toFixed(0);
      dom.wasmSizeReadout.textContent = `cosim_bridge_wasm.wasm (${kb} KB)`;
      setStatus("ready", "WASM READY", `${kb} KB`);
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
      const kb = state.wasmBytes ? `${(state.wasmBytes / 1024).toFixed(0)} KB` : "WASM";
      setStatus("ready", "WASM READY", `${kb} \u00B7 ${state.lastWallMs.toFixed(1)} ms`);
      dom.errorBanner.hidden = true;
      renderAll(msg.response);
      return;
    }

    if (msg.type === "error") {
      setStatus("error", "ENGINE FAULT", "");
      dom.errorBanner.textContent = `[cosim-bridge-wasm] ${msg.error}`;
      dom.errorBanner.hidden = false;
    }
  };

  worker.onerror = (err) => {
    setStatus("error", "WORKER ERROR", "");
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
  renderBindingsTable(resp);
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
    dom.ercSchemaBadge.textContent = `${erc.schema} \u00B7 ${erc.total} violation${erc.total === 1 ? "" : "s"}${truncNote}`;
    dom.ercTbody.innerHTML = (erc.diagnostics || [])
      .map(
        (d) => `<tr>
          <td><span class="erc-code-pill">${escapeHtml(d.code)}</span></td>
          <td class="mono" style="color: var(--neon-orange);">${escapeHtml(d.path || "(document root)")}</td>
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
  const shaShort = resp.manifest_sha256 ? resp.manifest_sha256.slice(0, 14) : "--";

  if (resp.status !== "ok" || !resp.simulation) {
    dom.kpiErcCard.setAttribute("data-alert", "violated");
    dom.kpiErcStatus.className = "kpi-value val-violated";
    dom.kpiErcStatus.textContent =
      resp.status === "erc_failed" ? "ERC VIOLATED" : "RUNTIME FAULT";
    const total = resp.erc_report && resp.erc_report.total ? resp.erc_report.total : 1;
    dom.kpiDomains.textContent =
      resp.status === "erc_failed"
        ? `${total} manifest rule violation${total === 1 ? "" : "s"}`
        : "halted during Coordinator run";

    dom.kpiHorizon.textContent = "HALTED";
    dom.kpiCommits.textContent = "0 commits / pre-bind gate";
    dom.kpiCrossings.textContent = "--";
    dom.kpiBreakpoints.textContent = "0 breakpoints";
    dom.kpiRollbacks.textContent = "--";
    dom.kpiSteps.textContent = "0 analog steps";
    dom.kpiVcd.textContent = "NOT EMITTED";
    dom.kpiVcdSub.textContent = "fix ERC to emit trace.vcd";
    dom.kpiRaw.textContent = "NOT EMITTED";
    dom.kpiSha.textContent = `sha256: ${shaShort}...`;
    return;
  }

  const sim = resp.simulation;
  const ts = sim.trace_summary;
  const coord = sim.coordinator;

  dom.kpiErcCard.setAttribute("data-alert", "met");
  dom.kpiErcStatus.className = "kpi-value val-met";
  dom.kpiErcStatus.textContent = "ERC CLEAN";
  dom.kpiDomains.textContent = sim.supply_domains
    .map((d) => `${d.name} ${d.nominal_voltage.toFixed(2)}V`)
    .join(" \u00B7 ");

  dom.kpiHorizon.textContent = fmtTimePsFromFs(coord.final_fs);
  dom.kpiCommits.textContent = `${coord.commits} commits / ${coord.max_deltas} max \u0394`;

  dom.kpiCrossings.textContent = `${coord.crossings} crossings`;
  dom.kpiBreakpoints.textContent = `${ts.breakpoint_count} L2E/Bidir breakpoints`;

  dom.kpiRollbacks.className =
    ts.rollback_count > 0 ? "kpi-value val-met" : "kpi-value";
  dom.kpiRollbacks.textContent = `${ts.rollback_count} rollbacks`;
  dom.kpiSteps.textContent = `${ts.step_count} kept steps (${sim.speculative ? "speculative" : "lockstep"})`;

  const stateSet = new Set();
  for (const lane of sim.digital_lanes) {
    if (lane.width === 1) {
      for (const tr of lane.transitions) stateSet.add(tr.state);
    }
  }
  const statesSeen = ["0", "1", "X", "Z"].filter((s) => stateSet.has(s)).join("/");
  dom.kpiVcd.textContent = `${ts.signal_count} sigs / ${ts.change_count} chg`;
  dom.kpiVcdSub.textContent = `${ts.vcd_timescale} \u00B7 states ${statesSeen || "--"}`;

  dom.kpiRaw.textContent = `${ts.point_count} pts \u00B7 ${ts.variable_count} vars`;
  dom.kpiSha.textContent = `sha256: ${shaShort}...`;
}

function renderNodeTabs(resp) {
  if (!resp.simulation || !resp.simulation.analog_nodes.length) {
    dom.nodeTabs.innerHTML = `<span class="tag-pill accent-red">no active analog node</span>`;
    return;
  }
  const nodes = resp.simulation.analog_nodes;
  if (state.selectedNodeIdx >= nodes.length) {
    state.selectedNodeIdx = 0;
  }
  dom.nodeTabs.innerHTML = nodes
    .map((n, idx) => {
      const active = idx === state.selectedNodeIdx ? " active" : "";
      return `<button type="button" class="node-tab-btn${active}" data-node-idx="${idx}">node: ${escapeHtml(
        n.name
      )} (${n.v_dd.toFixed(2)}V ${escapeHtml(n.supply_domain)})</button>`;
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

function renderBindingsTable(resp) {
  if (!resp.simulation || !resp.simulation.bindings.length) {
    dom.bindingsCountBadge.textContent = "0 resolved bindings (ERC gated)";
    dom.bindingsTbody.innerHTML = `<tr><td colspan="9" style="color: var(--fog-400);">Manifest validation did not produce a bound partition. Resolve ERC diagnostics above to inspect resolved connect-module parameters.</td></tr>`;
    return;
  }

  const bindings = resp.simulation.bindings;
  dom.bindingsCountBadge.textContent = `${bindings.length} bound port${bindings.length === 1 ? "" : "s"}`;
  dom.bindingsTbody.innerHTML = bindings
    .map((b) => {
      const portLabel = b.bits ? `${b.digital_port}[${b.bits}]` : b.digital_port;
      const dirCls = `dir-${b.direction}`;
      const threshStr =
        b.v_il_resolved !== null && b.v_ih_resolved !== null
          ? `${b.v_il_resolved.toFixed(3)} V / ${b.v_ih_resolved.toFixed(3)} V`
          : "--";
      const rampStr =
        b.t_rise_fs !== null && b.t_fall_fs !== null
          ? `${(b.t_rise_fs / 1000).toFixed(1)} / ${(b.t_fall_fs / 1000).toFixed(1)} ps`
          : "--";
      const filtStr =
        b.t_glitch_fs !== null
          ? `${(b.t_glitch_fs / 1000).toFixed(1)} ps / ${
              b.t_x_grace_fs !== null ? `${(b.t_x_grace_fs / 1000).toFixed(1)} ps` : "off"
            }`
          : "--";
      const policyParts = [];
      if (b.mode) policyParts.push(b.mode);
      if (b.x_policy) policyParts.push(`X:${b.x_policy}`);

      return `<tr>
        <td style="color: var(--fog-200); font-weight: 700;">${escapeHtml(portLabel)}</td>
        <td><span class="dir-badge ${dirCls}">${escapeHtml(b.direction)}</span></td>
        <td style="color: var(--neon-orange);">${escapeHtml(b.profile)}</td>
        <td style="color: var(--neon-cyan);">${escapeHtml(b.analog_nodes.join(", "))}</td>
        <td>${escapeHtml(b.supply_domain)} (${b.v_dd.toFixed(2)} V)</td>
        <td class="num">${escapeHtml(threshStr)}</td>
        <td class="num">${escapeHtml(rampStr)}</td>
        <td class="num">${escapeHtml(filtStr)}</td>
        <td style="color: var(--fog-400);">${escapeHtml(policyParts.join(" \u00B7 ") || "receiver")}</td>
      </tr>`;
    })
    .join("");
}

function renderOscilloscope(resp) {
  const W = 1220;
  const LEFT = 228;
  const RIGHT = 1184;
  const PLOT_W = RIGHT - LEFT;

  if (resp.status !== "ok" || !resp.simulation || !resp.simulation.analog_nodes.length) {
    state.scopeGeometry = null;
    const H = 300;
    dom.scopeSvg.setAttribute("viewBox", `0 0 ${W} ${H}`);
    const diags = (resp.erc_report && resp.erc_report.diagnostics) || [];
    const lines = diags.slice(0, 4).map((d, idx) => {
      const y = 138 + idx * 28;
      return `<text x="72" y="${y}" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12.5">
        <tspan fill="#ff4d4d" font-weight="700">[${escapeXml(d.code)}]</tspan>
        <tspan fill="#ffa028"> ${escapeXml(d.path || "<root>")}:</tspan>
        <tspan fill="#8d97a5"> ${escapeXml(d.message.slice(0, 96))}${d.message.length > 96 ? "..." : ""}</tspan>
      </text>`;
    });
    if (resp.status === "runtime_fault" && resp.runtime_error) {
      lines.push(
        `<text x="72" y="145" fill="#ff4d4d" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12.5">${escapeXml(
          resp.runtime_error.slice(0, 120)
        )}</text>`
      );
    }

    dom.scopeSvg.innerHTML = `
      <rect x="24" y="24" width="${W - 48}" height="${H - 48}" fill="#10141b" stroke="#ff4d4d" stroke-width="1.4" />
      <rect x="25" y="25" width="${W - 50}" height="38" fill="rgba(255, 77, 77, 0.09)" />
      <line x1="24" y1="63" x2="${W - 24}" y2="63" stroke="rgba(255, 77, 77, 0.45)" stroke-width="1" />
      <text x="44" y="49" fill="#ff4d4d" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12.5" font-weight="700" letter-spacing="1">
        OSCILLOSCOPE STANDBY :: ${resp.status === "erc_failed" ? "MANIFEST ELECTRICAL-RULE CHECK REJECTED BOUNDARY" : "BOUNDARY RUNTIME FAULT"}
      </text>
      <text x="72" y="102" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="13">
        cosim_bridge::manifest halted execution before Coordinator startup so invalid electrical stamps never reach an engine:
      </text>
      ${lines.join("")}
      <text x="72" y="${H - 46}" fill="#3ee0e8" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="12">
        -&gt; Click "Auto-Repair ERC Mismatches &amp; Simulate" above or edit the Partition Manifest below to resume waveform capture.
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

  const TOP_PAD = 24;
  const LANE_H = 34;
  const LANE_GAP = 6;
  const digStartY = TOP_PAD + 16;
  const digTotalH = lanes.length * (LANE_H + LANE_GAP);

  const analogHeaderY = digStartY + digTotalH + 14;
  const bpStripY = analogHeaderY + 16;
  const vTopY = bpStripY + 14;
  const vHeight = 186;
  const vBotY = vTopY + vHeight;

  const iTopY = vBotY + 26;
  const iHeight = 58;
  const iBotY = iTopY + iHeight;
  const axisY = iBotY + 18;
  const totalH = axisY + 28;

  dom.scopeSvg.setAttribute("viewBox", `0 0 ${W} ${totalH}`);

  const xOf = (fs) => LEFT + (Math.min(stopFs, Math.max(0, fs)) / stopFs) * PLOT_W;

  // Compute voltage Y scale with clean padding for ringing overshoot/undershoot.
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

  // Compute branch current Y scale (symmetric around 0 mA).
  let maxAbsI = 0.05;
  for (const cur of node.i_drv_ma) {
    const a = Math.abs(cur);
    if (a > maxAbsI) maxAbsI = a;
  }
  maxAbsI *= 1.15;
  const yOfI = (ma) => iTopY + iHeight / 2 - (ma / maxAbsI) * (iHeight / 2);

  const parts = [];

  // SVG Defs: X-state red diagonal hatch + subtle neon glow filter
  parts.push(`<defs>
    <pattern id="x-hatch" width="8" height="8" patternUnits="userSpaceOnUse" patternTransform="rotate(45)">
      <rect width="8" height="8" fill="rgba(255, 77, 77, 0.16)" />
      <line x1="0" y1="0" x2="0" y2="8" stroke="rgba(255, 77, 77, 0.65)" stroke-width="2" />
    </pattern>
    <filter id="tube-glow" x="-10%" y="-20%" width="120%" height="140%">
      <feGaussianBlur stdDeviation="1.8" result="blur" />
      <feMerge>
        <feMergeNode in="blur" />
        <feMergeNode in="SourceGraphic" />
      </feMerge>
    </filter>
  </defs>`);

  // Section Headers in Left Gutter
  parts.push(
    `<text x="14" y="${TOP_PAD + 4}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">4-STATE DIGITAL VCD</text>`
  );
  parts.push(
    `<text x="${LEFT}" y="${TOP_PAD + 4}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">t = 0 .. ${fmtTimePsFromFs(
      stopFs
    )} ($timescale ${escapeXml(sim.trace_summary.vcd_timescale)})</text>`
  );

  // Shared Vertical Time Gridlines (choose clean round divisor 8, 6, or 5)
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
      `<line x1="${gx}" y1="${digStartY - 4}" x2="${gx}" y2="${iBotY}" stroke="#1b222e" stroke-width="1" />`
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

  // Gutter separator
  parts.push(
    `<line x1="${LEFT}" y1="${TOP_PAD - 4}" x2="${LEFT}" y2="${iBotY}" stroke="#232a36" stroke-width="1.2" />`
  );
  parts.push(
    `<line x1="${RIGHT}" y1="${TOP_PAD - 4}" x2="${RIGHT}" y2="${iBotY}" stroke="#232a36" stroke-width="1" />`
  );

  // Track Y positions of receiver lanes for vertical crossing alignment lines
  let primaryObsBottomY = digStartY + digTotalH;

  // Render 4-State Digital VCD Lanes
  lanes.forEach((lane, idx) => {
    const y0 = digStartY + idx * (LANE_H + LANE_GAP);
    const yHigh = y0 + 5;
    const yLow = y0 + LANE_H - 5;
    const yMid = (yHigh + yLow) / 2;

    if (lane.role === "e2l_in" || lane.role === "bidir_obs") {
      primaryObsBottomY = yLow;
    }

    // Lane background track
    parts.push(
      `<rect x="${LEFT}" y="${y0}" width="${PLOT_W}" height="${LANE_H}" fill="rgba(16, 20, 27, 0.65)" stroke="#1a202b" stroke-width="0.8" />`
    );

    // Role pill + signal name in left gutter
    const roleMeta = {
      l2e_out: { tag: "L2E", color: "#ffa028" },
      bidir_intent: { tag: "DRV", color: "#ffa028" },
      e2l_in: { tag: "E2L", color: "#3ee0e8" },
      bidir_obs: { tag: "OBS", color: "#3ee0e8" },
      internal: { tag: "PRB", color: "#8d97a5" }
    }[lane.role] || { tag: "SIG", color: "#8d97a5" };

    parts.push(
      `<rect x="14" y="${y0 + 8}" width="30" height="16" fill="#0b0e13" stroke="${roleMeta.color}" stroke-width="0.9" />`
    );
    parts.push(
      `<text x="29" y="${y0 + 19.5}" text-anchor="middle" fill="${roleMeta.color}" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5" font-weight="700">${roleMeta.tag}</text>`
    );

    const dispName =
      lane.width > 1 ? `${lane.name}[${lane.width - 1}:0]` : lane.name;
    const trimmedName =
      dispName.length > 22 ? `\u2026${dispName.slice(-21)}` : dispName;
    parts.push(
      `<text x="50" y="${y0 + 20.5}" fill="#c6cdd6" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="11.5">${escapeXml(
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
            }" fill="rgba(255, 160, 40, 0.12)" />`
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
          // High-impedance Z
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

        // Vertical edge connector from previous state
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
        // Multi-bit vector bus polygon
        const hasX = cur.state.includes("X");
        const stroke = hasX ? "#ff4d4d" : "#3ee0e8";
        const fill = hasX
          ? "rgba(255, 77, 77, 0.14)"
          : "rgba(62, 224, 232, 0.08)";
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

  // Analog Track Section Title & Frame
  parts.push(
    `<text x="14" y="${analogHeaderY}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">ANALOG NODE V(t)</text>`
  );
  const pullInfo =
    node.r_pull_ohm !== null
      ? ` \u00B7 Rpull ${Math.round(node.r_pull_ohm)}\u03A9`
      : "";
  parts.push(
    `<text x="${LEFT}" y="${analogHeaderY}" fill="#ffa028" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10.5" font-weight="700">v(${escapeXml(
      node.name
    )}) \u00B7 domain ${escapeXml(node.supply_domain)} (${node.v_dd.toFixed(
      2
    )} V) \u00B7 Ctotal ${(node.c_total_f * 1e15).toFixed(0)} fF${escapeXml(
      pullInfo
    )}</text>`
  );

  // Breakpoint Strip Label & Track
  parts.push(
    `<text x="14" y="${bpStripY + 4}" fill="#cc7d1a" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">L2E/Bidir Breakpoints</text>`
  );
  parts.push(
    `<line x1="${LEFT}" y1="${bpStripY}" x2="${RIGHT}" y2="${bpStripY}" stroke="#232a36" stroke-width="1" />`
  );

  // Main Analog Voltage Box
  parts.push(
    `<rect x="${LEFT}" y="${vTopY}" width="${PLOT_W}" height="${vHeight}" fill="rgba(11, 14, 19, 0.85)" stroke="#232a36" stroke-width="1" />`
  );

  // VDD & VSS Reference Lines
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

  // Dual-Threshold Hysteresis Band (Vil .. Vih)
  if (node.v_il !== null && node.v_ih !== null) {
    const yVih = yOfV(node.v_ih);
    const yVil = yOfV(node.v_il);
    const bandTop = Math.min(yVih, yVil);
    const bandH = Math.abs(yVil - yVih);

    parts.push(
      `<rect x="${LEFT}" y="${bandTop.toFixed(1)}" width="${PLOT_W}" height="${bandH.toFixed(
        1
      )}" fill="rgba(255, 160, 40, 0.065)" />`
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
    parts.push(
      `<text x="${RIGHT - 8}" y="${(bandTop + bandH / 2 + 3.5).toFixed(
        1
      )}" text-anchor="end" fill="rgba(255, 160, 40, 0.55)" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="9.5">HYSTERESIS / X-GRACE BAND</text>`
    );
  }

  // Breakpoint Diamonds & Faint Ramp-Corner Guides
  for (const bpFs of node.breakpoints_fs) {
    if (bpFs > stopFs) continue;
    const bx = xOf(bpFs);
    parts.push(
      `<line x1="${bx.toFixed(1)}" y1="${bpStripY + 4}" x2="${bx.toFixed(
        1
      )}" y2="${vBotY}" stroke="rgba(255, 160, 40, 0.16)" stroke-width="1" stroke-dasharray="2 3" />`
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

  // Threshold Crossing Vertical Alignment Guides (Analog Crossing -> Digital VCD Lane)
  for (const cr of node.crossings) {
    const cx = xOf(cr.tick_fs);
    const cy = yOfV(cr.voltage);
    parts.push(
      `<line x1="${cx.toFixed(1)}" y1="${primaryObsBottomY}" x2="${cx.toFixed(
        1
      )}" y2="${cy.toFixed(
        1
      )}" stroke="rgba(62, 224, 232, 0.35)" stroke-width="1.1" stroke-dasharray="3 3" />`
    );
  }

  // Open-Circuit Thevenin Target / Ramp Curve v_th(t)
  if (node.ticks_fs.length > 1) {
    const vthPts = node.ticks_fs
      .map((t, i) => `${xOf(t).toFixed(1)},${yOfV(node.v_drv[i]).toFixed(1)}`)
      .join(" ");
    parts.push(
      `<polyline points="${vthPts}" fill="none" stroke="#3ee0e8" stroke-width="1.35" stroke-dasharray="5 3" opacity="0.72" />`
    );

    // Continuous Solved Node Voltage Curve v(node)
    const vNodePts = node.ticks_fs
      .map((t, i) => `${xOf(t).toFixed(1)},${yOfV(node.v_node[i]).toFixed(1)}`)
      .join(" ");
    parts.push(
      `<polyline points="${vNodePts}" fill="none" stroke="#ffa028" stroke-width="2.35" filter="url(#tube-glow)" />`
    );
  }

  // Threshold Crossing Dots on V(node)
  for (const cr of node.crossings) {
    const cx = xOf(cr.tick_fs);
    const cy = yOfV(cr.voltage);
    parts.push(
      `<circle cx="${cx.toFixed(1)}" cy="${cy.toFixed(
        1
      )}" r="3.8" fill="#0b0e13" stroke="#3ee0e8" stroke-width="2" />`
    );
  }

  // Branch Current Sub-Track i_drv(t)
  parts.push(
    `<text x="14" y="${iTopY - 7}" fill="#8d97a5" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10" font-weight="700" letter-spacing="0.8">BRANCH CURRENT I(t)</text>`
  );
  parts.push(
    `<text x="${LEFT}" y="${iTopY - 7}" fill="#3ee0e8" font-family="ui-monospace, SFMono-Regular, Menlo, monospace" font-size="10">i_drv(${escapeXml(
      node.name
    )}) [SPICE .raw current in mA]</text>`
  );
  parts.push(
    `<rect x="${LEFT}" y="${iTopY}" width="${PLOT_W}" height="${iHeight}" fill="rgba(11, 14, 19, 0.85)" stroke="#232a36" stroke-width="1" />`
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
      )}" fill="rgba(62, 224, 232, 0.09)" />`
    );
    parts.push(
      `<polyline points="${iPts}" fill="none" stroke="#3ee0e8" stroke-width="1.5" />`
    );
  }

  // Interactive Hover Cursor Overlay Group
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

  // Set default readout summary
  dom.cursorReadout.textContent = `Showing ${lanes.length} VCD lanes + v(${node.name}) across ${node.ticks_fs.length} SPICE .raw points (${node.breakpoints_fs.length} breakpoints, ${node.crossings.length} threshold crossings). Hover to probe.`;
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
      else regionTag = " [IN HYSTERESIS BAND]";
    }

    const digSummary = g.lanes
      .map((l) => {
        const shortName = l.name.split(".").slice(-2).join(".");
        const val = sampleDigitalAt(l, snapTick);
        return `${shortName}=${l.width > 1 ? `b${val}` : val}`;
      })
      .join(" \u00B7 ");

    dom.cursorReadout.textContent = `v(${g.node.name})=${vVal.toFixed(
      3
    )}V${regionTag} \u00B7 v_th=${vTh.toFixed(2)}V \u00B7 i_drv=${iMa.toFixed(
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
  for (const btn of dom.presetGrid.querySelectorAll(".preset-btn")) {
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

  dom.ctrlSpeculative.addEventListener("change", () => {
    state.speculative = dom.ctrlSpeculative.checked;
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
