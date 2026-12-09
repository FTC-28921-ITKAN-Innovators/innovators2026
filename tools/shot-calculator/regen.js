// Makes the robot's shot tables from the web app without a browser.
//
//   node tools/shot-calculator/regen.js           writes ShotTable.java and MovingShotTable.java
//   node tools/shot-calculator/regen.js --check   only checks that the committed tables are up to date
//
// It runs the page's own script (index.html) with a tiny fake page, presses
// "Use the robot's table settings" (efficiency stays at its default), waits for the moving table,
// and copies both Java files. Needs only Node, no packages. Takes a few seconds.
const fs = require('fs');
const path = require('path');

const here = __dirname;
const outDir = path.join(here, '..', '..', 'TeamCode', 'src', 'main', 'java', 'org', 'firstinspires', 'ftc', 'teamcode', 'shooting');
const check = process.argv.includes('--check');

const html = fs.readFileSync(path.join(here, 'index.html'), 'utf8');
const script = html.slice(html.indexOf('<script>') + 8, html.lastIndexOf('</script>'));

// The fake page: every element the script asks for is a plain object.
const els = {}, handlers = {};
const element = id => ({
  id, value: '', textContent: '', style: {}, dataset: {}, hidden: false, disabled: false, min: '', max: '',
  clientWidth: 640, clientHeight: 400, tBodies: [{ innerHTML: '' }], _html: '',
  get innerHTML() { return this._html; },
  set innerHTML(h) { this._html = h; if (id === 'ctl') readInputs(h); },
});
const get = id => els[id] || (els[id] = element(id));
// The inputs are built as HTML text: read their starting values out of it.
function readInputs(h) {
  for (const m of h.matchAll(/<input type="number" id="(\w+)" step="[^"]*" value="([^"]*)"/g)) get(m[1]).value = m[2];
  for (const m of h.matchAll(/<select id="(\w+)">(.*?)<\/select>/g)) {
    const opts = [...m[2].matchAll(/<option value="(\w+)"( selected)?/g)];
    get(m[1]).value = (opts.find(o => o[2]) || opts[0])[1];
  }
}
Object.assign(get('dist'), { value: '60' });
get('mSpeed').value = '40'; get('mDir').value = '90'; get('mLat').value = '0.10';
global.document = { getElementById: get, addEventListener: (type, f) => { handlers[type] = f; } };
global.ResizeObserver = class { observe() {} };
global.requestAnimationFrame = f => setTimeout(f, 0);

// Indirect eval runs it like a browser would. A direct eval makes the flights about 10x slower.
(0, eval)(script);
handlers.click({ target: { closest: () => ({ id: 'robotSet', dataset: {} }) } });

const started = Date.now();
const finish = () => {
  if (els.javaMove.textContent === 'Calculating…' || Date.now() - started < 200) {
    if (Date.now() - started > 120000) { console.error('Timed out waiting for the moving table.'); process.exit(2); }
    return setTimeout(finish, 50);
  }
  const files = [['ShotTable.java', els.java.textContent], ['MovingShotTable.java', els.javaMove.textContent]];
  for (const [, text] of files) {
    if (!text.startsWith('package ')) { console.error('The web app did not make a table:\n' + text.slice(0, 300)); process.exit(2); }
  }
  const strip = s => s.replace(/\r/g, '');
  let stale = 0;
  for (const [name, text] of files) {
    const file = path.join(outDir, name);
    const now = fs.existsSync(file) ? fs.readFileSync(file, 'utf8') : '';
    if (strip(now) === strip(text)) { console.log(`${name}: up to date`); continue; }
    if (check) { console.error(`${name}: OUT OF DATE (run without --check to remake it)`); stale++; }
    else { fs.writeFileSync(file, text); console.log(`${name}: written`); }
  }
  console.log(els.status.textContent);
  process.exit(stale ? 1 : 0);
};
finish();
