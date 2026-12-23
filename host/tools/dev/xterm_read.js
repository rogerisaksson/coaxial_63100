// xterm.js headless, laid as VS Code lays its terminal's, for tools/dev/xterm_read.py: node xterm_read.js HEADLESS UNICODE11 COLS ROWS,
// the two its packages' folders. A line of JSON in is a step - {"w": base64} bytes the program wrote, {"size": [cols, rows]} the window dragged,
// {"seen": 1} the screen asked for, {"cells": base64, "size": [cols, rows]} a frame's own cells held against it; a line out is
// {"reply": base64}, what the terminal answers the program, {"seen": {...}}, the screen as it stands, or {"held": {...}}.
'use strict';
const path = require('path');
const readline = require('readline');

const [headless, unicode11, cols, rows] = process.argv.slice(2);
const { Terminal } = require(path.resolve(headless));
const { Unicode11Addon } = require(path.resolve(unicode11));

// VS Code's defaults: the kitty keyboard protocol spoken (terminal.integrated.enableKittyKeyboardProtocol), Windows'
// own key records not (enableWin32InputMode), widths by Unicode 11 (unicodeVersion), a thousand lines kept (scrollback).
const laid = (size, scrollback) => {
  const made = new Terminal({ cols: size[0], rows: size[1], allowProposedApi: true, scrollback,
    vtExtensions: { kittyKeyboard: true, win32InputMode: false } });
  made.loadAddon(new Unicode11Addon());
  made.unicode.activeVersion = '11';
  return made;
};
const term = laid([Number(cols), Number(rows)], 1000);

const say = (told) => process.stdout.write(JSON.stringify(told) + '\n');
term.onData((reply) => say({ reply: Buffer.from(reply, 'utf8').toString('base64') }));

// The normal screen whether shown or not: its lines from the first one kept, the last empty ones left out, and the
// cursor's place among them.
function normal() {
  const buffer = term.buffer.normal, lines = [];
  for (let y = 0; y < buffer.length; y++) lines.push(buffer.getLine(y).translateToString(true));
  while (lines.length && !lines[lines.length - 1]) lines.pop();
  return { lines, cursor: [buffer.cursorX, buffer.baseY + buffer.cursorY] };
}

// The screen: its buffer, modes and kitty flags, its rows as text, how many rows reach the last column, the cells
// each glyph past ASCII takes, and the normal screen.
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
    size: [term.cols, term.rows], lines, edge, widths, normal: normal() };
}

// A colour as xterm.js holds it: the terminal's own, a palette's by its number (16 or 256 alike: drawn the same), or
// its red, green and blue; a cell's attributes by a letter each, those set.
const colour = (mode, value) => (mode === 0 ? 'default' : mode === 0x3000000 ? '#' + value.toString(16).padStart(6, '0')
  : 'p' + value);
const flags = (c, names) => names.split('').filter((name) => ({ b: c.isBold(), i: c.isItalic(), d: c.isDim(),
  u: c.isUnderline(), k: c.isBlink(), r: c.isInverse(), h: c.isInvisible(), s: c.isStrikethrough(), o: c.isOverline() })[name]).join('');
// A cell's look, all of it; and as much of it as a blank cell shows - its ground, inverted its ink, and its lines.
const look = (c) => `${colour(c.getFgColorMode(), c.getFgColor())}/${colour(c.getBgColorMode(), c.getBgColor())}` +
  `/${flags(c, 'bidukrhso')}`;
const ground = (c) => (c.isInverse() ? colour(c.getFgColorMode(), c.getFgColor()) + '/r'
  : colour(c.getBgColorMode(), c.getBgColor()) + '/') + flags(c, 'uso');

// The frame's cells laid on a terminal of their own of the frame's size, held against the screen cell by cell: a
// glyph not the frame's is stale, a blank one in another ground erased wrong, a glyph in another look drawn wrong -
// each counted, its first three told (column, row, what is shown, what the frame means).
function held(cells, size, done) {
  const model = laid(size, 0);
  model.write(cells, () => {
    const shown = term.buffer.active, meant = model.buffer.active;
    const told = { size, window: [term.cols, term.rows], stale: [0, []], erased: [0, []], looks: [0, []] };
    const at = (kind, x, y, a, b) => {
      told[kind][0] += 1;
      if (told[kind][1].length < 3) told[kind][1].push(`${x},${y} ${a} for ${b}`);
    };
    for (let y = 0; y < Math.min(size[1], term.rows); y++) {
      const s = shown.getLine(shown.viewportY + y), m = meant.getLine(y);
      for (let x = 0; x < Math.min(size[0], term.cols); x++) {
        const a = s.getCell(x), b = m.getCell(x), ga = a.getChars() || ' ', gb = b.getChars() || ' ';
        if (ga !== gb || a.getWidth() !== b.getWidth()) at('stale', x, y, JSON.stringify(ga), JSON.stringify(gb));
        else if (gb.trim() === '' && ground(a) !== ground(b)) at('erased', x, y, ground(a), ground(b));
        else if (gb.trim() !== '' && look(a) !== look(b)) at('looks', x, y, look(a), look(b));
      }
    }
    model.dispose();
    done(told);
  });
}

// Each step after the one before it is taken in: a write ends when xterm.js has parsed it.
let last = Promise.resolve();
readline.createInterface({ input: process.stdin }).on('line', (line) => {
  const step = JSON.parse(line);
  last = last.then(() => new Promise((done) => {
    if (step.w !== undefined) {
      term.write(Buffer.from(step.w, 'base64'), done);
    } else if (step.cells !== undefined) {
      held(Buffer.from(step.cells, 'base64'), step.size, (told) => { say({ held: told }); done(); });
    } else {
      if (step.size) term.resize(step.size[0], step.size[1]);
      else say({ seen: seen() });
      done();
    }
  }));
}).on('close', () => last.then(() => process.exit(0)));
