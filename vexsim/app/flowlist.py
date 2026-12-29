"""An item of a list in brackets moved to another place in it: a YAML flow list's
(app/yamledit.py) or a C++ braced one's (app/cppedit.py), written on one line or over several.

The items trade places and what's between them stays: the commas, the line breaks and the
indentation. A comment goes with the item it's about:

- the comment lines just above an item (a blank line parts them from it),
- the comment at the end of its line, if it's the only item on that line,
- a comment of C++'s other kind (``/* ... */``) beside it: before its comma, or in front of it.

Any other stays where it is: one that ends a line of several items, one after the opening
bracket, one under the last item. Where a comment to the end of a line would come to stand before
something on its line (the list's closing bracket, say), that goes on a line of its own.
"""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass

YAML_COMMENT = r"#[^\r\n]*"
CPP_COMMENT = r"//[^\r\n]*|/\*.*?\*/"
_SPACES = r"(?P<line>[ \t]*\r?\n)|(?P<space>[ \t]+)"


@dataclass
class _Item:
    """An item's text and the comments that go with it."""

    text: str
    above: str = ""  # whole lines, their line breaks too
    front: str = ""  # on its line, before it
    beside: str = ""  # just after it, before its comma
    end: str = ""  # at the end of its line, after its comma


@dataclass
class _Gap:
    """What's between two items (or an item and a bracket), without the comments of either."""

    comma: str = ""  # up to the comma and with it ("": there's none)
    rest: str = ""


def move_item(
    text: str,
    inside: tuple[int, int],
    items: Sequence[tuple[int, int]],
    index: int,
    to: int,
    comment: str,
    newline: str,
) -> str:
    """``text`` with item ``index`` of the list between the brackets at ``inside`` moved to the
    place ``to``. ``items``: where each is. Raises ValueError where there's more between two items
    than spaces, a comma and comments."""
    first, last = inside
    ends = [first, *(end for _, end in items)]
    starts = [*(start for start, _ in items), last]
    if any(a > b for a, b in zip(ends, starts, strict=True)):
        raise ValueError("its items aren't written one after another")
    made = [_Item(text[start:end]) for start, end in items]
    gaps = []
    for k, (a, b) in enumerate(zip(ends, starts, strict=True)):
        before = made[k - 1] if k else None
        after = made[k] if k < len(made) else None
        broken = k < 2 or "\n" in text[ends[k - 1] : starts[k - 1]] or "\n" in made[k - 1].text
        gaps.append(_read(text[a:b], before, after, comment, alone=broken))
    pad = _indent(text, starts[:-1])
    made.insert(to, made.pop(index))
    out = text[:first] + gaps[0].comma + gaps[0].rest
    for item, gap in zip(made, gaps[1:], strict=True):
        if item.above:
            line = out[out.rfind("\n") + 1 :]
            if line.strip() or "\n" not in out:  # it follows something on its line
                out, line = out.rstrip(" \t") + newline, pad
            else:
                out = out[: len(out) - len(line)]
            out += item.above + line
        out += item.front + item.text + item.beside
        rest = gap.rest
        if "\n" in gap.comma:  # (a comma at the start of the next line)
            out += item.end + gap.comma
        else:
            out += gap.comma + item.end
            if _to_the_end(item.end) and not re.match(r"[ \t]*\r?\n", rest):
                rest = newline + pad + rest.lstrip(" \t")
        out += rest
    return out + text[last:]


def _read(
    gap: str, before: _Item | None, after: _Item | None, comment: str, *, alone: bool
) -> _Gap:
    """A gap's text, its comments given to the items they go with. ``alone``: nothing else in the
    list is on the line that ``before`` ends."""
    parts = rf"(?P<comment>{comment})|(?P<comma>,)|{_SPACES}|(?P<other>.)"
    tokens = [(m.lastgroup, m.group()) for m in re.finditer(parts, gap, re.DOTALL)]
    kinds = [kind for kind, _ in tokens]
    if "other" in kinds or kinds.count("comma") > 1:
        raise ValueError("there's more between its items than commas and comments")
    comma = kinds.index("comma") if "comma" in kinds else None
    line = kinds.index("line") if "line" in kinds else None
    end = len(tokens) if line is None else line  # the first line's part of the gap
    taken = set()  # the tokens that go with an item

    def take(where: Sequence[int]) -> str:
        """These tokens' text, the space before a comment with it."""
        taken.update(where)
        return "".join(tokens[k][1] for k in where)

    def spaced(k: int) -> list[int]:
        return [k - 1, k] if k and kinds[k - 1] == "space" else [k]

    if before is not None:
        for k in range(end):
            if kinds[k] != "comment":
                continue
            block = tokens[k][1].endswith("*/") and tokens[k][1].startswith("/*")
            if block and (comma is None or k < comma):
                before.beside += take(spaced(k))
            elif (line is not None or after is None) and alone:
                before.end += take(spaced(k))
    if after is not None:
        last = max((k for k, kind in enumerate(kinds) if kind == "line"), default=None)
        if last is None:  # on the line of what's before it
            start = next((k for k in range(end) if kinds[k] == "comment" and k not in taken), end)
            after.front = take(range(start, len(tokens)))
        else:
            start = next((k for k in range(last, len(tokens)) if kinds[k] == "comment"), None)
            after.front = take(range(start, len(tokens))) if start is not None else ""
            top = last + 1  # the lines of comments just above its own
            while True:
                above = max((k for k in range(top - 1) if kinds[k] == "line"), default=None)
                row = [] if above is None else kinds[above:top]
                if "comment" not in row or "comma" in row:
                    break
                top = above + 1
            after.above = take(range(top, last + 1))
    left = [text if k not in taken else "" for k, (_, text) in enumerate(tokens)]
    cut = 0 if comma is None else comma + 1
    return _Gap("".join(left[:cut]), "".join(left[cut:]))


def _to_the_end(comments: str) -> bool:
    """Whether one of these comments takes what's after it on its line in too."""
    return bool(re.sub(r"/\*.*?\*/", "", comments, flags=re.DOTALL).strip())


def _indent(text: str, starts: Sequence[int]) -> str:
    """The indentation of the list's items: the first's that starts a line (the first's, where
    none does)."""
    lines = [text[text.rfind("\n", 0, start) + 1 : start] for start in starts]
    own = next((line for line in lines if not line.strip()), None)
    return own if own is not None else " " * len(lines[0])
