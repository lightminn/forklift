"""One-token edits of the real configuration files (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.6).

Only the value token of ``key: <scalar | one-line flow list | one-line flow mapping>`` is replaced, so the comments
around and inside a block survive; anything else (a block value, a key inside a flow mapping, an anchor or alias) is
refused. A one-line flow mapping is replaced whole, and only by a mapping with the same keys in the same order. All
edits of one call land in one atomic write under ``<file>.lock``: read, check, temporary file, fsync, rename,
directory fsync. Before the rename nothing is written (``not_written``); a directory fsync failure after it is
reported apart (``written_durability_unknown``).
"""

from __future__ import annotations

import fcntl
import hashlib
import math
import os
import re
import tempfile
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path

import yaml

_PLAIN_IN_FLOW = re.compile(r"[A-Za-z_][A-Za-z0-9_.\-]*")


class ConfigPatchRefused(Exception):
    """The file was left as it was: ``code`` says why, ``detail`` adds the key or the cause."""

    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


@dataclass(frozen=True)
class PatchResult:
    status: str  # "written" | "written_durability_unknown"
    path: str
    before: bytes = b""  # the bytes replaced and the bytes written, as read and made under the file lock
    after: bytes = b""

    @property
    def before_sha256(self) -> str:
        return hashlib.sha256(self.before).hexdigest()

    @property
    def after_sha256(self) -> str:
        return hashlib.sha256(self.after).hexdigest()


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _construct_unique(loader, node, deep=False):
    seen = set()
    for key_node, _value in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in seen:
            raise ConfigPatchRefused("duplicate_key", str(key))
        seen.add(key)
    return loader.construct_mapping(node, deep=deep)


_UniqueKeyLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_unique)


def load_unique(text: str):
    """The document, refusing a mapping that names a key twice (``duplicate_key``)."""
    try:
        return yaml.load(text, Loader=_UniqueKeyLoader)  # noqa: S506 -- a SafeLoader subclass
    except yaml.YAMLError as exc:
        raise ConfigPatchRefused("not_yaml", str(exc)) from exc


def strict_equal(a, b) -> bool:
    """Equal values of equal types all the way down (``False`` is not ``0``, ``1`` is not ``1.0``)."""
    if type(a) is not type(b):
        return False
    if isinstance(a, dict):  # keys with their types too: False and 0 hash and compare alike
        return (len(a) == len(b) and all(strict_equal(ka, kb) for ka, kb in zip(a, b, strict=True))
                and all(strict_equal(a[k], b[k]) for k in a))
    if isinstance(a, list):
        return len(a) == len(b) and all(strict_equal(x, y) for x, y in zip(a, b, strict=True))
    if isinstance(a, float) and math.isnan(a):
        return math.isnan(b)
    return a == b


def _scalar_token(value, flow: bool = False) -> str:
    if value is None:
        return "null"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ConfigPatchRefused("bad_value", repr(value))
        out = repr(value)
        mant, e, exp = out.partition("e")
        if e and "." not in mant:  # YAML 1.1 reads 1e-06 as a string: it needs the dot
            out = f"{mant}.0e{exp}"
        return out
    if isinstance(value, str):
        if flow and not _PLAIN_IN_FLOW.fullmatch(value):
            return "'" + value.replace("'", "''") + "'"  # anything beyond plain word characters is quoted
        out = yaml.safe_dump(value, default_flow_style=True, allow_unicode=True, width=10**9).strip()
        if out.endswith("\n..."):
            out = out[: -len("\n...")]
        return out.removesuffix("...").strip()
    raise ConfigPatchRefused("bad_value", f"{type(value).__name__} is not a scalar")


def _token(value) -> str:
    if isinstance(value, dict):
        return "{" + ", ".join(f"{_scalar_token(k, True)}: {_scalar_token(v, True)}" for k, v in value.items()) + "}"
    if isinstance(value, list | tuple):
        return "[" + ", ".join(_scalar_token(v, True) for v in value) + "]"
    return _scalar_token(value)


def _find(root, keys):
    """The (key node, value node) of the key path in a composed document."""
    node, pair = root, None
    for k in keys:
        if not isinstance(node, yaml.MappingNode):
            raise ConfigPatchRefused("no_key", ".".join(keys))
        if node.flow_style:
            raise ConfigPatchRefused("not_a_line_value", ".".join(keys))  # a key inside a flow mapping
        for kn, vn in node.value:
            if isinstance(kn, yaml.ScalarNode) and kn.value == k:
                pair = (kn, vn)
                node = vn
                break
        else:
            raise ConfigPatchRefused("no_key", ".".join(keys))
    return pair


def _value_span(lines, keys, kn, vn):
    """(line, start column, end column) of the value token, or a refusal."""
    name = ".".join(keys)
    line = vn.start_mark.line
    if vn.end_mark.line != line or kn.start_mark.line != line:
        raise ConfigPatchRefused("not_a_line_value", name)
    if isinstance(vn, yaml.MappingNode | yaml.SequenceNode):
        if not vn.flow_style:
            raise ConfigPatchRefused("not_a_line_value", name)
        if any(not isinstance(c, yaml.ScalarNode) for pair in _children(vn) for c in pair):
            raise ConfigPatchRefused("not_a_line_value", f"{name} is nested")
    text = lines[line]
    start, end = vn.start_mark.column, vn.end_mark.column
    rest = text[end:].strip()
    if rest and not rest.startswith("#"):
        raise ConfigPatchRefused("not_a_line_value", f"{name}: more on the line")
    if text[: kn.start_mark.column].strip():
        raise ConfigPatchRefused("not_a_line_value", f"{name}: another key before it")
    return line, start, end


def _children(vn):
    if isinstance(vn, yaml.MappingNode):
        return list(vn.value)
    return [(c,) for c in vn.value]


def _get(data, keys):
    for k in keys:
        data = data[k]
    return data


def _strip(data, keys):
    """A deep copy of ``data`` without the leaves at the key paths (what must stay as it was)."""
    import copy

    out = copy.deepcopy(data)
    for path in keys:
        node = out
        for k in path[:-1]:
            node = node[k]
        node[path[-1]] = "<edited>"
    return out


def _fsync_dir(directory: str) -> None:
    fd = os.open(directory, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _anchor_lines(text: str) -> set[int]:
    """Lines holding an anchor (``&x``) or an alias (``*x``) token."""
    out = set()
    for tok in yaml.scan(text, Loader=yaml.SafeLoader):
        if isinstance(tok, yaml.AnchorToken | yaml.AliasToken):
            out.add(tok.start_mark.line)
    return out


def patch_config(path, edits: Mapping[tuple[str, ...], object], *,
                 validate: Callable[[bytes], None] | None = None, expect_sha256: str | None = None) -> PatchResult:
    """Replace the value token of each key path in ``edits`` by its new value, in one atomic write.

    ``validate`` (the operating loader of this file) gets the candidate bytes and must not raise, or nothing is
    written (``loader_refused``). ``expect_sha256``: the hash of the bytes the caller read and decided on; checked
    under the file lock, so a file another writer replaced in between is not written over (``changed_since_read``)."""
    path = Path(path)
    if not edits:
        raise ConfigPatchRefused("no_edits")
    with open(f"{path}.lock", "a+") as lock:  # noqa: PTH123
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            raw = path.read_bytes()
        except OSError as exc:
            raise ConfigPatchRefused("not_written", f"read: {exc}") from exc
        if expect_sha256 is not None and hashlib.sha256(raw).hexdigest() != expect_sha256:
            raise ConfigPatchRefused("changed_since_read", f"{path}: sha256 {hashlib.sha256(raw).hexdigest()[:12]}, "
                                                           f"read as {expect_sha256[:12]}")
        text = raw.decode("utf-8")
        before = load_unique(text)
        root = yaml.compose(text, Loader=yaml.SafeLoader)
        lines = text.split("\n")
        anchored = _anchor_lines(text)
        spans = []
        for keys, value in edits.items():
            keys = tuple(keys)
            kn, vn = _find(root, keys)
            if vn.start_mark.line in anchored or _alias_target(root, vn):
                raise ConfigPatchRefused("anchor_or_alias", ".".join(keys))
            line, start, end = _value_span(lines, keys, kn, vn)
            old = _get(before, keys)
            if isinstance(vn, yaml.MappingNode):
                if not isinstance(value, dict) or list(value) != list(old):
                    raise ConfigPatchRefused("flow_mapping_keys", ".".join(keys))
            elif isinstance(value, dict):
                raise ConfigPatchRefused("not_a_line_value", ".".join(keys))
            spans.append((line, start, end, _token(value), keys, value))
        spans.sort(key=lambda s: (s[0], s[1]))
        for a, b in zip(spans, spans[1:], strict=False):
            if a[0] == b[0]:
                raise ConfigPatchRefused("not_a_line_value", "two edits on one line")
        new_lines = list(lines)
        for line, start, end, token, _keys, _value in reversed(spans):
            t = new_lines[line]
            new_lines[line] = t[:start] + token + t[end:]
        new_text = "\n".join(new_lines)
        after = load_unique(new_text)
        for _line, _s, _e, _t, keys, value in spans:
            want = list(value) if isinstance(value, tuple) else value
            if not strict_equal(_get(after, keys), want):
                raise ConfigPatchRefused("value_mismatch", ".".join(keys))
        edited = [s[4] for s in spans]
        if not strict_equal(_strip(before, edited), _strip(after, edited)):
            raise ConfigPatchRefused("other_values_changed")
        new_raw = new_text.encode("utf-8")
        if validate is not None:
            try:
                validate(new_raw)
            except Exception as exc:  # noqa: BLE001 -- any refusal of the operating loader
                raise ConfigPatchRefused("loader_refused", str(exc)) from exc
        mode = path.stat().st_mode & 0o7777
        fd, tmp = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        try:
            try:
                with os.fdopen(fd, "wb") as f:
                    f.write(new_raw)
                    f.flush()
                    os.fsync(f.fileno())
                os.chmod(tmp, mode)
                os.replace(tmp, path)
            except OSError as exc:
                raise ConfigPatchRefused("not_written", str(exc)) from exc
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)
        try:
            _fsync_dir(str(path.parent))
        except OSError:
            return PatchResult("written_durability_unknown", str(path), raw, new_raw)
        return PatchResult("written", str(path), raw, new_raw)


def _alias_target(root, target) -> bool:
    """Whether ``target`` is reached from more than one place in the document (an anchor used by an alias)."""
    count = 0
    stack = [root]
    seen_ids = []
    while stack:
        node = stack.pop()
        if node is target:
            count += 1
        if any(node is s for s in seen_ids):
            continue
        seen_ids.append(node)
        if isinstance(node, yaml.MappingNode):
            for k, v in node.value:
                stack.extend((k, v))
        elif isinstance(node, yaml.SequenceNode):
            stack.extend(node.value)
    return count > 1


__all__ = ["ConfigPatchRefused", "PatchResult", "load_unique", "patch_config", "strict_equal"]
