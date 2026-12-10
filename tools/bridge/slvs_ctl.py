"""slvs_ctl: send one request to a running SolveSpace over the bridge.

    python slvs_ctl.py [--pid N | --sandbox NAME] [--timeout S] [--answer A ...] <verb> [args...]
    python slvs_ctl.py instances
    python slvs_ctl.py [--pid N] sandbox new|apply|list|close|reset|journal [NAME] [--force]

The result is printed as JSON on stdout; messages SolveSpace captured go to
stderr, each as `<code>: <text>` when it has a code (codes don't change with
the language), and an error as `error: [<code>: ]<why>`. Exit status 1 on an
error, 2 on bad usage.

--answer A (yes, no, ok, cancel or file:<path>; repeatable, in order) sends
`answer-next` on the same connection just before the verb, for the dialogs it
would raise: the server keeps answers for the connection they came on, and
each run of slvs_ctl is a connection of its own, so `answer-next` sent as a
verb by itself is gone when it exits.
"""
from __future__ import annotations

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slvs_bridge as sb  # noqa: E402

USAGE = __doc__.strip().split("\n\n")[1]

# Paths the server is to use (screenshot's, snapshot's, answer-next's
# `file <path>`) are made absolute, from here, by Connection.call, since the
# server's working directory isn't ours; and `wait` and `settle` are waited for
# as long as they're given, plus --timeout.


def _usage(msg: str = "") -> int:
    if msg:
        print("slvs_ctl: " + msg, file=sys.stderr)
    print(USAGE, file=sys.stderr)
    return 2


def _print_messages(messages, codes=None) -> None:
    texts = [sb.message_text(m) for m in messages or []]
    for line in sb.coded_lines(texts, codes or []):
        print(line, file=sys.stderr)


def _sandbox(sub: str, rest: list[str], pid: int | None, timeout: float) -> object:
    force = "--force" in rest
    rest = [a for a in rest if a != "--force"]
    if sub == "list":
        return sb.sandbox_list()
    if not rest:
        raise sb.SandboxError("sandbox %s needs a name" % sub)
    name = rest[0]
    live = "pid:%d" % pid if pid is not None else None
    if sub == "new":
        return sb.sandbox_new(name, live, timeout=timeout)
    if sub == "apply":
        return sb.sandbox_apply(name, force=force, live=live, timeout=timeout)
    if sub == "close":
        return sb.sandbox_close(name)
    if sub == "reset":
        return sb.sandbox_reset(name, live, timeout=timeout)
    if sub == "journal":
        return sb.sandbox_journal(name)
    raise sb.SandboxError("no sandbox command %r (new, apply, list, close, reset, journal)" % sub)


# What lasts only as long as the connection it's sent on: said so when it's
# sent as a verb by itself, since slvs_ctl's connection closes as it exits.
_CONNECTION_ONLY = {
    "answer-next": ("answer-next lasts only for the connection it's sent on, and this one "
                    "closes as slvs_ctl exits, so these answers are dropped unused; give them "
                    "with the request they're for, on the same connection: "
                    "slvs_ctl --answer yes click property delete"),
    "batch-begin": ("a batch is its connection's, and ends, folded, when that closes, as this "
                    "one does as slvs_ctl exits; a batch over several requests needs one "
                    "connection (slvs_bridge.Connection) for all of them"),
}


def main(argv: list[str]) -> int:
    pid = None
    sandbox = None
    timeout = sb.DEFAULT_TIMEOUT
    answers: list[str] = []
    i = 0
    # Options come before the verb; everything after it is the verb's.
    while i < len(argv) and argv[i].startswith("--"):
        opt = argv[i]
        if opt == "--help":
            print(USAGE)
            return 0
        if i + 1 >= len(argv):
            return _usage("%s needs a value" % opt)
        val = argv[i + 1]
        try:
            if opt == "--pid":
                pid = int(val)
            elif opt == "--sandbox":
                sandbox = val
            elif opt == "--timeout":
                timeout = float(val)
            elif opt == "--answer":
                sb.answer_params([val])  # checked now, sent with the verb
                answers.append(val)
            else:
                return _usage("unknown option " + opt)
        except ValueError:
            return _usage("bad value for %s: %r" % (opt, val))
        i += 2
    if i < len(argv) and argv[i] == "-h":
        print(USAGE)
        return 0
    if i >= len(argv):
        return _usage("no verb given")
    if pid is not None and sandbox is not None:
        return _usage("give --pid or --sandbox, not both")
    verb, args = argv[i], argv[i + 1:]
    if answers and verb in ("instances", "sandbox"):
        return _usage("--answer goes with a request to SolveSpace, not with %s" % verb)
    if answers and verb == "answer-next":
        return _usage("--answer and answer-next both give answers: use --answer, with the "
                      "verb they're for")

    try:
        if verb == "instances":
            result = [sb.public_instance(x) for x in sb.list_instances()]
        elif verb == "sandbox":
            if not args:
                return _usage("sandbox needs a command")
            if sandbox is not None:
                return _usage("--sandbox doesn't go with sandbox commands")
            result = _sandbox(args[0], args[1:], pid, timeout)
            if isinstance(result, dict) and "messages" in result:
                _print_messages(result.pop("messages"), result.pop("codes", None))
        else:
            target = sandbox if sandbox is not None else "live"
            # (A sandbox refuses batch-begin itself: apply makes the batch.)
            if verb in _CONNECTION_ONLY and not (sandbox is not None and
                                                 sb.sandbox_refusal(verb, args)):
                print("slvs_ctl: warning: " + _CONNECTION_ONLY[verb], file=sys.stderr)
            with sb.connect(target, pid=pid, timeout=timeout) as conn:
                # answer-next and the verb on this one connection, as the
                # server keeps answers for the connection they came on.
                result = conn.call_answered(answers, verb, *args)
                _print_messages(conn.last_messages, conn.last_codes)
    except sb.BridgeError as e:
        print("error: " + e.coded_error, file=sys.stderr)
        _print_messages(e.messages, e.codes)
        return 1
    except (OSError, ValueError) as e:
        # An argument that can't be sent (a line break in it), a file that
        # can't be written...: said in a line, not as a traceback.
        print("error: " + " ".join(str(e).split()), file=sys.stderr)
        return 1
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
