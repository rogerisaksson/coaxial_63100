// xterm.js headless, laid as VS Code lays its terminal's, for tools/dev/xterm_read.py: node xterm_read.js HEADLESS UNICODE11 COLS ROWS,
// the two its packages' folders. A line of JSON in is a step - {"w": base64} bytes the program wrote, {"size": [cols, rows]} the window dragged,
// {"seen": 1} the screen asked for; a line out is {"reply": base64}, what the terminal answers the program, or
// {"seen": {...}}, the screen as it stands.
'use strict';
const path = require('path');
const readline = require('readline');

const [headless, unicode11, cols, rows] = process.argv.slice(2);
const { Terminal } = require(path.resolve(headless));
const { Unicode11Addon } = require(path.resolve(unicode11));

// VS Code's defaults: the kitty keyboard protocol spoken (terminal.integrated.enableKittyKeyboardProtocol), Windows'
// own key records not (enableWin32InputMode), widths by Unicode 11 (unicodeVersion).
const term = new Terminal({ cols: Number(cols), rows: Number(rows), allowProposedApi: true, scrollback: 0,
  vtExtensions: { kittyKeyboard: true, win32InputMode: false } });
term.loadAddon(new Unicode11Addon());
term.unicode.activeVersion = '11';

const say = (told) => process.stdout.write(JSON.stringify(told) + '\n');
term.onData((reply) => say({ reply: Buffer.from(reply, 'utf8').toString('base64') }));

// The screen: its buffer, modes and kitty flags, its rows as text, how many rows reach the last column, and the
// cells each glyph past ASCII takes.
function seen() {
  const buffer = term.buffer.active, lines = [], widths = {};
  let edge = 0;
  for (let y = 0; y < term.rows; y++) {
    const line = buffer.getLine(buffer.viewportY + y);
    lines.push(line.translateToString(true));
    edge += line.getCell(term.cols - 1).getChars().trim() !== '' ? 1 : 0;
    for (let x = 0; x < term.cols; x++) {
      const cell = line.getCell(x), glyph = cell.getChars();
      if (glyph && glyph.codePointAt(0) > 0x7e) widths[glyph] = cell.getWidth();
    }
  }
  return { buffer: buffer.type, modes: term.modes, kitty: term._core.coreService.kittyKeyboard,
    size: [term.cols, term.rows], lines, edge, widths };
}

// Each step after the one before it is taken in: a write ends when xterm.js has parsed it.
let last = Promise.resolve();
readline.createInterface({ input: process.stdin }).on('line', (line) => {
  const step = JSON.parse(line);
  last = last.then(() => new Promise((done) => {
    if (step.w !== undefined) {
      term.write(Buffer.from(step.w, 'base64'), done);
    } else {
      if (step.size) term.resize(step.size[0], step.size[1]);
      else say({ seen: seen() });
      done();
    }
  }));
}).on('close', () => last.then(() => process.exit(0)));
