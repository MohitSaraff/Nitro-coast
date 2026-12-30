/* Generates the world and meshes its chunks off the main thread. Messages: { t, id, ... } -> { id, r } with transferred buffers. */
importScripts('world.js', 'city.js');
let W = null, city = null;
const buffers = (r, out = []) => { if (r) for (const v of Object.values(r)) { if (ArrayBuffer.isView(v)) out.push(v.buffer); else if (v && typeof v === 'object') buffers(v, out); } return out; };
const JOBS = {
  gen: (m) => { W = PDWorld.createWorld(m.seed); city = null; return { copy: W.data }; },
  use: (m) => { W = PDWorld.createWorld(m.seed, m.data); city = null; return null; },
  tile: (m) => W.buildTile(m.x, m.z, m.size),
  road: (m) => W.buildRoadCell(m.cx, m.cz, m.lod),
  trees: (m) => W.buildTrees(m.cx, m.cz, m.count),
  city: (m) => (city ||= PDCity.create(W)).cell(m.cx, m.cz, m.near),
  far: (m) => ({ rec: W.buildFarTrees(m.cx, m.cz, m.count) })
};
onmessage = (e) => {
  const m = e.data, r = JOBS[m.t](m);
  if (r && r.copy) postMessage({ id: m.id, r: r.copy }); // the worker keeps using this data, so it is cloned instead of transferred
  else postMessage({ id: m.id, r }, buffers(r));
};
