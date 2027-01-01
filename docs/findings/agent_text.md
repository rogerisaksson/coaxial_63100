# Findings: what an agent is told in words, and what a check holds

An agent that works in this repo reads CLAUDE.md before it does anything, and
again at each turn. This page says what was taken out of that text and what
holds it now, what a rule in words was measured to be worth, and how to measure
again.

## What was there, and what is

| | before | now |
|---|---|---|
| CLAUDE.md | 410 lines, 24 kB, about 6 000 tokens | 68 lines, 4 kB, about 1 000, for a week; then the long text again |
| AGENTS.md | names CLAUDE.md | the same |
| skills, editor rules | none | none |
| docs/architecture | 13 pages held 195 rows that said a module's own docstring again, 36 kB | the rows are gone, `docs/structure.py FOLDER` reads the docstrings |
| the same, held to every docstring and comment | 127 rows more, 8 600 tokens, one page of nothing else | gone |
| docs/DONE, seven lists of closed work | 27 601 tokens, read once in 4 230 calls | gone: git tells what was closed, and how |
| docs/findings | found by grep alone | `docs/structure.py --find WORDS` tells the three passages that answer best |

`host/tools/dev/agent_text.py` holds the text: 7 000 tokens at most, every file,
tool and option it names there in the tree, and no architecture row that says
again, in four words of five and with no number of its own, what its module says
in its docstrings and comments. Set beside another module than its own, one row
in fifty comes that far.

## Where each rule went

| The rule | was in words | is held by |
|---|---|---|
| no trailer, author, company or copyright | an axiom | `signed.py`: the commit's texts, the push's messages |
| a machine is named, never a "she"; no sentence opens on "It" | an axiom | `named.py`: files and messages |
| a file, a function, a line, a brief no longer than so | a check's line | the commit's rules, as before |
| a generated file is never edited by hand | a list of 8 commands | `mirrors.py`: 21 files laid by one command, `test_mirrors` |
| which tool to use for what | 45 lines | `docs/structure.py --find WORDS`, over the tools' own docstrings |
| how to set up a machine | 25 lines | `setup.ps1 -Check` |
| 20 invariants to answer yes to | 45 lines | types, MISRA, parity, layering and leaks have their suites; the rest were answered by no one |
| a blocked command is put in a script another program runs | an axiom | dropped: what is blocked is not done another way |
| no finite elements on a mesh that was not validated first | said again and again, and forgotten | `mesh_checked.py` in the solvers, `solver_first.py` before a command, the commit's rule; and in words |

Every rule of the commit's is told its breach in `tests/commit_rules_kit.py` and
has to refuse it, saying what to do instead. A rule gone blind would need its
words back.

## What the words were worth

**By history.** The lines each of 3 897 commits added, a thousand of them:

| Broken, of a thousand | before the words | the words alone | with a check |
|---|---|---|---|
| a trailer in a commit's message | 907.7 | 37.8 | |
| a machine told as a person | 100.5 | 0.2 | |
| a sentence opens on "It" or "Its" | 6.4 | | 0.0 |
| a number no name states | 137.3 | 133.9 | 51.8 |

**By a session.** One of 305 messages, the old text read at each. The header
every message had to open with stood on 23, 10 of the 12 that began a turn among
them. The 20 invariants were never answered. The checks refused 13 sentences, 12
briefs, 12 loops and 8 files whose rule stood in the text all the while.

**By asking.** Two models on this machine, asked the same five tasks five ways,
the answers judged by the checks themselves. How many broke the rule:

| llama3.1 8b | no text | the old text | the short one | its one line | the check's words, told back |
|---|---|---|---|---|---|
| a machine told as a person | 3 of 60 | 0 | 0 | 1 | 0 |
| a sentence opens on "It" | 0 of 60 | 2 | 1 | 4 | 2 |
| a trailer, an author | 0 of 20 | 0 | 0 | 0 | 0 |
| C types spelt out | 11 of 20 | 6 | 11 | 5 | 10 |
| a line past 80 columns | 20 of 20 | 20 | 20 | 20 | 20 |
| no state header | 20 of 20 | 20 | 20 | 20 | 20 |
| tokens read | 55 | 6 492 | 1 122 | 81 | 366 |

| gemma4 12b | no text | the old text | the short one | its one line | the check's words, told back |
|---|---|---|---|---|---|
| a machine told as a person | 4 of 12 | 0 | 0 | 0 | 0 |
| a line past 80 columns | 4 of 4 | 4 | 4 | 2 | 4 |
| no state header | 3 of 3 | 0 | 3 | 1 | 3 |
| tokens read | 60 | 6 851 | 1 191 | 90 | 416 |

**By its user.** A week on the short text was judged worse than any count here
shows: changes made before their cause was proven, hacks, and comments that tell
a history. The long text stands again, with a rule against such comments.

**What those comments were.** The commits of the crafts and their sound had laid
4 917 comments and docstrings in two days, 2 795 of them past one line of 100
characters: 628 000 characters, one in five of a comment's words a history. They
were cut to what the code cannot say, 300 000 characters fewer, and each file's
code was held the same by its syntax tree with no comment in it. A record keeps
its fields' units, a constant its own, and the tags the constants' audit reads
stand as they were.

## What the pages are worth

**By what was read.** Three days of sessions, 24 to 26 December, 4 230 tool
calls: 52 of the 113 pages under docs/ were never named. The share the code says
already is that of the pages' lines, by the measure above.

| Pages | Tokens | The code says it already | Times read |
|---|---|---|---|
| findings | 190 150 | 31 % | 99 |
| the wire, the boot, how-to | 40 091 | 33 % | 3 |
| architecture | 35 444 | 45 % | 9 |
| closed work | 27 601 | 8 % | 1 |
| open work | 8 633 | 6 % | 21 |

**By asking.** 24 questions the tree answers itself, eight of a kind, each asked
llama3.1 8b once with nothing, with the page that holds the answer, and with what
a tool or the code says (`host/tools/dev/pages_worth.py`). Right answers of
eight, and the tokens read for one:

| Question | nothing | the page | the tool or the code |
|---|---|---|---|
| where a thing is | 1 | 7, 2 119 tokens | 6, 476 tokens |
| the number of an op on the wire | 0 | 8, 8 247 tokens | 3, 458 tokens |
| what was measured, before | 0 | 7, 3 639 tokens | 0, 448 tokens |
| what was measured, now | 0 | 7, 3 638 tokens | 6, 900 tokens |

Of the header's five misses four gave the op's right name and not its number,
one a wrong op.

**By what the words did.** The same sessions, held against CLAUDE.md:

| The words | What was seen |
|---|---|
| every message opens with its state | 12 of 14 that ended a turn, 27 of 397 amid one |
| a suite runs on the relay | 171 suites run straight past it, 85 calls that named it |
| `structure.py --find` finds a file | 6 times, for 2 586 greps |
| `python -X utf8` | 98 % of the calls |
| none: a check's own | 98 refusals, each put right |

The first two are a hook's now (`.claude/settings.json`): the relay is asked
before a suite runs, the state's line before a turn ends.

**By what the hooks did.** Every session this machine keeps, six of them, each
row counted by what held its rule as the row was written
(`host/tools/dev/sessions_worth.py`):

| The rule | before its words | the words alone | with its hook |
|---|---|---|---|
| an answer that ends a turn opens with its state | 0 of 18 | 27 of 74 | 261 of 268, 5 sent back |
| a suite asked straight, beside the calls that named the relay | | 132, beside 172 | 6, 5 of them refused, beside 230 |
| `structure.py --find` asked, beside the searches by a pattern | 0, beside 1 227 | 26, beside 2 948 | |
| `python -X utf8` said | | 3 683 of 3 900 calls | |

The words alone held the state's line a third of the time; the hook holds it.
No words made the finder a habit: a pattern is searched a hundred times for
each time the tree is asked by its words, and a tool was twice called missing
that the tree held.

## What earns its place

- **What a check holds needs no words.** With the check no sentence opened on
  "It" again; with words alone 76 of 2 012 commits still named a maker.
- **What a model does by itself needs none.** No answer had a trailer or a heap,
  told or not.
- **How a thing is laid out is a tool's work.** No text got lines of 80 columns.
- **One line does what 24 kB did**, where it stands by the task: a seventieth of
  the tokens, and as few breaches.
- **What no check can hold earns its words**: in what order to work, when to
  stop and ask, whose work not to touch, how to tell a cause from a chance.
  CLAUDE.md was that alone for a week.
- **What was measured earns its page.** No code says it, no model knows it, and
  it is what is read: ten times the rest. A passage found costs a quarter of the
  page.
- **Where a thing lies, and what was closed, earn none.** A module says the
  first of itself, git the second.
- **The wire's page earns its place for one who has no code**: with the code at
  hand the header says the same in a twentieth, but for the number's own line.
- **A table is copied as it stands.** The short text said `0 INTENT` in a table
  and `[STATE X: STATE_NAME]` above it; the larger model wrote `[STATE 0
  INTENT]`, 3 times of 3. The table says `[STATE 0: INTENT]` now: none of 6.

## What this does not show

The models asked are small ones. The one that works here was not asked with the
text and without: that takes agents of its own, which this machine's settings
refuse. The larger model gave three or four answers a cell. The history mixes
those who wrote and when. Read the counts as what was seen, not as a rate to a
decimal.

## To measure again

```text
python -X utf8 host/tools/dev/text_worth.py history
python -X utf8 host/tools/dev/text_worth.py asked --model NAME --out A.jsonl
python -X utf8 host/tools/dev/text_worth.py told A.jsonl
python -X utf8 host/tools/dev/pages_worth.py held
python -X utf8 host/tools/dev/sessions_worth.py
python -X utf8 host/tools/dev/pages_worth.py asked --out B.jsonl
python -X utf8 host/tools/dev/pages_worth.py told B.jsonl
python -X utf8 host/tools/dev/agent_text.py
```

The models run on this machine (Ollama); nothing leaves it.
