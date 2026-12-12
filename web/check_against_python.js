// Run with: node web/check_against_python.js  (checks the browser planner against Python's exported results in routes.json)
const B = require(__dirname + "/planner.js");
const D = require(__dirname + "/routes.json");
let agree=0, tot=0, pyok={}, jsok={};
for (const [name, L] of Object.entries(D.layouts)) {
  const w = B.makeWorld(L.obstacles), g = B.buildGrid(w);
  let diff=0; for (let k=0;k<g.n*g.n;k++) if (String(g.blocked[k]) !== L.grid.blocked[k]) diff++;
  console.log(name, "grid ms", g.ms.toFixed(1), "free js", g.free.toFixed(3), "py", L.grid.free, "cells differ", diff, (diff/8100*100).toFixed(1)+"%");
  for (const [key, o] of Object.entries(L.orders)) {
    const [drink, extra, table] = key.split("|");
    const d = B.decide(drink.replace(" ","_"), extra ? [extra] : [], {one:1,two:2,three:3}[table], L.present);
    if (!o.task) { if (d.task) console.log("rule mismatch", name, key); continue; }
    if (JSON.stringify(d.task.stations) !== JSON.stringify(o.task[0])) console.log("stations mismatch", key, d.task.stations, o.task[0]);
    for (const P of ["A*","RRT"]) {
      const r = B.planRoute(P, w, g, [...d.task.stations, d.task.table, B.HOME]);
      tot++; if (r.ok === o.plans[P].ok) agree++;
      pyok[P]=(pyok[P]||0)+o.plans[P].ok; jsok[P]=(jsok[P]||0)+r.ok;
    }
  }
}
console.log("order success agree", agree, "/", tot, "py", pyok, "js", jsok);
