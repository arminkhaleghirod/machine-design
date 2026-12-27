// Draws the written half of the page from content.js and the packed model. Sections with nothing to say are left out.
import * as C from './content.js';

export function renderReport({model, checks, esc, fmt}){
  const by = Object.fromEntries(model.subs.map(s => [s.id, s])), rows = Object.values(checks).flatMap(c => c.rows), fail = rows.filter(r => !r[5]);
  const ratio = r => r[4] === 'max' ? r[2] / r[1] : r[1] / r[2], thin = rows.filter(r => r[5] && r[1] && r[2] && ratio(r) >= 1 && ratio(r) < 1.03).length;
  const num = v => Math.abs(v) >= 1000 ? fmt(Math.round(v)) : String(+v.toPrecision(3)), sum = (a, f) => a.reduce((s, x) => s + f(x), 0);
  const lead = k => C.LEAD[k] ? `<p class="lead">${esc(C.LEAD[k])}</p>` : '', part = (id, title, body, on = true) => on ? `<section id="${id}"><h2>${title}</h2>${lead(id)}${body}</section>` : '';
  const bar = (v, max, bad, need) => `<div class="t${bad ? ' b' : ''}"><i style="width:${Math.max(.8, 100 * v / max)}%"></i><u style="left:${100 * need / max}%"></u></div>`;
  const count = ids => ids ? `${fmt(sum(ids, i => by[i]?.pieces || 0))} pieces, ${sum(ids, i => checks[i]?.rows.length || 0)} checks` : '';
  const T = model.table, mass = sum(model.subs, s => s.mass);
  return [
    T ? part('numbers', 'The machine in numbers', `<div class="scroll"><table class="perf"><tr><th></th>${T.cols.map(c => `<th>${esc(c)}</th>`).join('')}</tr>${T.rows.map(([n, ...v]) => `<tr><th>${esc(n)}</th>${v.map(x => `<td>${esc(x)}</td>`).join('')}</tr>`).join('')}</table></div>
      <p class="under">${esc(T.note || '')} The model weighs ${mass > 2000 ? fmt(Math.round(mass / 1000)) + ' tonnes' : fmt(Math.round(mass)) + ' kg'}.</p>`) : '',
    C.PICTURES.length ? `<section id="pictures"><div class="pics">${C.PICTURES.map(([f, t]) => `<figure><img src="img/${f}" alt="${esc(t)}" loading="lazy"><figcaption>${esc(t)}</figcaption></figure>`).join('')}</div></section>` : '',
    part('did', 'What was done', `<div class="cols">${C.DID.map(([a, b]) => `<div><h3>${esc(a)}</h3><p>${esc(b)}</p></div>`).join('')}</div>`, C.DID.length),
    part('caught', 'Problems the numbers caught', C.CAUGHT.map(c => `<div class="fix"><div><h3>${esc(c.t)}</h3><p>${esc(c.p)}</p></div><div class="bars"><em>Before</em>${bar(c.before[0], c.max, true, c.need[0])}<b>${esc(c.before[1])}</b><em>After</em>${bar(c.after[0], c.max, false, c.need[0])}<b>${esc(c.after[1])}</b><small>${esc(c.what)}, ${esc(c.need[1])}</small></div></div>`).join('')
      + (C.ALSO.length ? `<h3 class="more">Also caught along the way</h3><ul class="also">${C.ALSO.map(x => `<li>${esc(x)}</li>`).join('')}</ul>` : ''), C.CAUGHT.length || C.ALSO.length),
    part('review', 'What the independent reviewer found', `<div class="rev">${C.REVIEW.map(([k, a, b]) => `<div class="${k}"><b>${{fixed:'Fixed', part:'Partly fixed', open:'Still open'}[k]}</b><p>${esc(a)}</p><p>${esc(b)}</p></div>`).join('')}</div>`, C.REVIEW.length),
    part('decisions', 'The big decisions', C.DECISIONS.map(([a, b]) => `<div class="dec"><h3>${esc(a)}</h3><p>${esc(b)}</p></div>`).join(''), C.DECISIONS.length),
    part('team', 'How the work was organized', `<div class="team">${C.TEAM.map(([n, boxes], i) => `<div class="lane${i ? '' : ' me'}"><b>${esc(n)}</b><div class="boxes">${boxes.map(([t, x, ids]) => `<div><strong>${esc(t)}</strong>${esc(x || count(ids))}</div>`).join('')}</div></div>`).join('')}</div>`, C.TEAM.length),
    part('drawings', 'The drawings', `<p class="lead">${C.DRAWINGS.length} sheets. Select one to read it at full size.</p><div class="shots">${C.DRAWINGS.map(([f, t]) => `<figure><button data-sheet="img/${f}.png" aria-label="Open ${esc(t)}"><img src="img/${f}-s.jpg" alt="" loading="lazy"></button><figcaption>${esc(t)}</figcaption></figure>`).join('')}</div>`, C.DRAWINGS.length),
    part('left', 'What is left before anyone could build it', `<div class="left">${C.LEFT.map(([a, l]) => `<div><h3>${esc(a)}</h3><ul>${l.map(x => `<li>${esc(x)}</li>`).join('')}</ul></div>`).join('')}</div>`, C.LEFT.length),
    `<section id="checks"><h2>Every check, with its limit</h2><p class="lead">${fmt(rows.length)} checks, ${fail.length ? `${fmt(rows.length - fail.length)} passing and ${fail.length} still open` : 'all passing'}.${thin ? ` ${thin} of them pass by less than 3 %.` : ''}</p>
${Object.entries(checks).map(([k, c]) => `<details><summary>${esc(by[k]?.name || k)}<span>${c.rows.filter(r => r[5]).length} of ${c.rows.length} pass</span></summary><div class="scroll"><table class="c"><tr><th>Check</th><th>Result</th><th>Limit</th><th>Method</th></tr>${c.rows.map(r => `<tr><td>${esc(r[0])}${r[5] ? '' : ' (open)'}</td><td class="n">${num(r[1])} ${esc(r[3])}</td><td class="n">${r[4] === 'max' ? 'at most' : 'at least'} ${num(r[2])}</td><td>${esc(r[6])}${r[7] === 'assumed' ? ' Uses an assumed input.' : ''}</td></tr>`).join('')}</table></div></details>`).join('')}</section>`,
    `<footer>${C.SOURCES.length ? `<h3>Sources</h3><ul>${C.SOURCES.map(([n, u]) => `<li><a href="${esc(u)}">${esc(n)}</a></li>`).join('')}</ul>` : ''}<p>${esc(C.FOOT)}</p></footer>`
  ].join('\n');
}
