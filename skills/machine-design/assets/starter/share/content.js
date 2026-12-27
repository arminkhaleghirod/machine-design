// Everything the written report says. Empty lists leave their section out. Counts and check tables come from the packed model.
export const DID = [];        // [heading, text]: what was done, in order
export const PICTURES = [];   // [file in img/, caption]. The first one is shown wide
export const CAUGHT = [];     // {t:heading, p:text, before:[value, label], after:[value, label], need:[value, label], max:scale end, what:quantity}: a problem the numbers caught, drawn as two bars
export const ALSO = [];       // one sentence each: smaller things caught on the way, your own mistakes included
export const REVIEW = [];     // ['fixed' | 'part' | 'open', finding, what happened to it]
export const DECISIONS = [];  // [decision, reason and what it cost]
export const TEAM = [];       // [lane name, [[box title, text, section keys for the counts], ...]]
export const DRAWINGS = [];   // [number, caption]: files img/<number>.png and img/<number>-s.jpg, made by tools.sheets
export const LEFT = [];       // [who or what it needs, [items]]: everything missing before it could be built. Never leave this empty
export const SOURCES = [];    // [name, address]
export const LEAD = {         // one sentence under a heading; drop a line to leave it out
  caught: 'Each of these looked fine on screen. The upright line marks what it had to reach.',
  left: 'This is a concept design. It is not ready for a factory, and these are the reasons.'
};
export const FOOT = 'Drawings and calculations are for review, not for manufacture.';
