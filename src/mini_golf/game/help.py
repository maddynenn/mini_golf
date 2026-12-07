"""Asking a person: for help (a stuck or lost ball), or to do something and press Enter.

    ask_for_help(node, reason, choices=None)   make the robot safe (club tucked,
                                               base stopped), then prompt()
    prompt(node, message, choices=None)        log the message and wait for a key
                                               press in the terminal

ask_for_help also notes the request and the answer in the run's game.json.
Both return what was typed: '' for just Enter, or one of choices (e.g. 'y' /
'n'), lower case. None if the terminal has no input (stdin closed), so the
caller can stop instead of waiting forever.

The terminal is read in a separate thread so ROS keeps running (a HelloNode
spins in its own thread anyway). The message is repeated every REPEAT_EVERY
seconds while waiting. Ctrl-C still stops the program.
"""
import queue
import threading

REPEAT_EVERY = 30.0     # s between reminders while waiting


def prompt(node, message, choices=None, repeat_every=REPEAT_EVERY, input_fn=input):
    """Log message, wait for a line on stdin and return it ('' = Enter).

    choices: allowed answers (case-insensitive); anything else asks again.
    input_fn: what reads a line (tests pass a fake).
    """
    log = node.get_logger()
    choices = None if choices is None else [c.lower() for c in choices]
    hint = 'press Enter' if choices is None else 'type ' + ' / '.join(choices) + ' and press Enter'
    text = f'{message} ({hint})'
    while True:
        log.warn(text)
        answer = _read_line(log, text, repeat_every, input_fn)
        if answer is None:
            log.error('prompt: no terminal input (stdin closed): not waiting')
            return None
        answer = answer.strip().lower()
        if choices is None or answer in choices:
            log.info(f'prompt: answered {answer!r}')
            return answer
        log.warn(f'prompt: {answer!r} is not one of {choices}')


def ask_for_help(node, reason, choices=None, repeat_every=REPEAT_EVERY, input_fn=input):
    """Make the robot safe, then ask a person for help. Returns the answer as prompt()."""
    _make_safe(node)
    node.get_logger().error(f'HELP NEEDED: {reason}')
    answer = prompt(node, f'HELP NEEDED: {reason}', choices, repeat_every, input_fn)
    _record(reason, answer)
    return answer


def _record(reason, answer):
    """Note the request in the run's game.json (game/record.py's latest record),
    if there is one: every help request of a game is then counted there."""
    import os
    from mini_golf.game import record
    rec = record.LAST
    if rec is None or not os.path.isdir(rec.dir):
        return
    try:
        rec.help(reason, answer=answer)
    except Exception:                    # the log must never stop the robot
        pass


def _read_line(log, text, repeat_every, input_fn):
    """A line from input_fn, read in a thread; None on EOF. Re-logs text every repeat_every s."""
    answers = queue.Queue()

    def read():
        try:
            answers.put(input_fn())
        except EOFError:
            answers.put(None)

    threading.Thread(target=read, daemon=True).start()
    while True:
        try:
            return answers.get(timeout=repeat_every)
        except queue.Empty:
            log.warn(f'still waiting: {text}')


def _make_safe(node):
    """Stop the base and tuck the club before waiting for a person."""
    from mini_golf.manipulation import arm      # here, so prompt() needs no robot code
    from mini_golf.navigation import base
    if hasattr(node, 'nav_cmd_vel'):
        base.stop_base(node)
    if arm.safe_to_drive(node) is False:
        arm.tuck(node)
