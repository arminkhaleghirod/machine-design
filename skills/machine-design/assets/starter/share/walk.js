// The guided tour. This file holds the words and the camera; index.html does the work and rarely needs a change.
// Each step says what to show, how to open it up, where to look from, and what to point at:
//   show: section keys, or null for everything. covers: draw parts marked cover=True. drop: a pattern of part names to hide.
//   cut: [axis, position in mm, side kept: 'low' or 'high']. run: turn the shafts. explode: 0 to 1.
//   look: [azimuth, elevation, padding]. Azimuth 0 looks along +Y from the front, 90 looks along -X from the far end. frame: {box:[x0,x1,y0,y1,z0,z1]} in mm.
//   labels: [section, pattern of the part name, caption, which copy or an exact [x, y, z] in mm]. At most four, on parts that can really be seen.
//   figures: [number, what it is]. The last step gets explore:true.
export const PAGE = {
  title: 'What this machine is, in one plain line',
  intro: 'One or two sentences: what it does, how it was made, and what a reader should take from this page.',
  keys: [['2 kN', 'design load']]                       // two headline results; pieces and checks are added by themselves
};
export const HERO = { show:null, covers:true, look:[-36, 15, 1.0] };
export const EXPLORE = { look:[-20, 40], last:[] };     // last: heavy inner sections to load after the outside
export const STEPS = [
  { id:'whole', nav:'The whole thing', title:'Where the force goes', show:null, covers:true, look:[-34, 18, 1.0],
    text:`<p>Say what the reader is looking at, following the force, the power or the material from one end to the other.</p>`,
    labels:[['example', /^Bearing stand/, 'Stand'], ['example', /^Shaft/, 'Shaft']] },
  { id:'inside', nav:'Inside', title:'What is inside', show:['example'], covers:false, cut:['y', 0, 'high'], look:[-10, 12, 1.0], run:true,
    text:`<p>One idea per stop: what the part does, or the reason behind a choice. Two short paragraphs at most.</p>`,
    figures:[['40 mm', 'shaft']], labels:[['example', /^Plain bearing/, 'Bush']], explore:true }
];
