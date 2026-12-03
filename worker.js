// 계산 담당 (Web Worker). 브라우저 안에서 Python(Pyodide)으로 PC용과 같은 엔진을 실행합니다.
// 도면 파일은 이 브라우저 안의 가상 디스크에만 놓이고 어떤 서버로도 보내지 않습니다.
importScripts("https://cdn.jsdelivr.net/pyodide/v0.27.2/full/pyodide.js");

const APP_FILES = [
  "webapi.py", "run_alignment.py", "run_cost.py",
  "railopt/__init__.py", "railopt/config.py", "railopt/corridor.py", "railopt/cost.py",
  "railopt/criteria.py", "railopt/crossing.py", "railopt/design_import.py", "railopt/dxf2kml.py", "railopt/engine.py", "railopt/fixed.py", "railopt/fmt.py", "railopt/georef.py",
  "railopt/horizontal.py", "railopt/output_dxf.py", "railopt/output_excel.py", "railopt/output_kml.py",
  "railopt/presets.py", "railopt/preview.py", "railopt/schema.py", "railopt/terrain.py",
  "railopt/tps.py", "railopt/verify.py", "railopt/vertical.py",
  "presets/설계기준.toml", "presets/차량.toml", "fonts/NanumGothic.ttf",
];
const QS = new URLSearchParams(self.location.search);
const VER = QS.get("v") || self.location.search.slice(1).split("&")[0] || "dev";
const MODE = QS.get("mode") || "align";     // align = 대안 자동생성(index.html), cost = 설계선형 공사비 산정(cost.html)
let py, api;
const post = (type, data) => self.postMessage({ type, ...data });

async function boot() {
  post("status", { text: "파이썬 불러오는 중" });
  py = await loadPyodide({
    stdout: (s) => post("log", { text: s }),
    stderr: (s) => post("log", { text: s, err: true }),
  });
  post("status", { text: "계산 패키지 불러오는 중 (처음 한 번은 1~2분)" });
  await py.loadPackage(["numpy", "scipy", "matplotlib", "contourpy", "micropip"]);
  await py.runPythonAsync("import micropip\nawait micropip.install(['ezdxf==1.4.5', 'openpyxl==3.1.5'])");
  post("status", { text: "계산 엔진 불러오는 중" });
  py.FS.mkdirTree("/app/railopt"); py.FS.mkdirTree("/app/presets"); py.FS.mkdirTree("/app/fonts");
  await Promise.all(APP_FILES.map(async (f) => {
    const r = await fetch("app/" + f + "?v=" + VER);
    if (!r.ok) throw new Error("엔진 파일을 받지 못했습니다: " + f);
    py.FS.writeFile("/app/" + f, new Uint8Array(await r.arrayBuffer()));
  }));
  py.runPython("import sys; sys.path.insert(0, '/app'); import os; os.chdir('/app')");
  api = py.pyimport("webapi");
  post("ready", { info: JSON.parse(MODE === "cost" ? api.info_cost() : api.info()) });
}

function pyError(e) {
  const s = String(e && e.message || e);
  // SystemExit 는 엔진이 사용자에게 보여주려고 만든 안내문입니다.
  const m = s.match(/SystemExit: ([\s\S]*)$/);
  return m ? m[1].trim() : s.split("\n").slice(-4).join("\n");
}

self.onmessage = async (ev) => {
  const { id, cmd, args } = ev.data;
  try {
    let out;
    if (cmd === "toml_load") out = JSON.parse(MODE === "cost" ? api.parse_toml_cost(args.text) : api.parse_toml(args.text));
    else if (cmd === "toml_dump") out = MODE === "cost" ? api.dump_toml_cost(JSON.stringify(args.cfg))
      : api.dump_toml(JSON.stringify(args.cfg), args.title || "철도선형 대안 자동생성 설정");
    else if (cmd === "inputs") {
      api.reset_inputs();
      for (const f of args.files) api.add_input(f.name, f.data);
      out = true;
    } else if (cmd === "layers") { api.layers(args.name); out = true; }
    else if (cmd === "run") {
      const res = JSON.parse(MODE === "cost" ? api.run_cost(JSON.stringify(args.cfg)) : api.run(JSON.stringify(args.cfg)));
      res.blobs = {};
      for (const f of res.files) {
        const name = f.split("/").pop();
        res.blobs[name] = py.FS.readFile(f);
      }
      out = res;
    }
    post("done", { id, out });
  } catch (e) {
    post("fail", { id, error: pyError(e) });
  }
};

boot().catch((e) => post("bootfail", { error: pyError(e) }));
