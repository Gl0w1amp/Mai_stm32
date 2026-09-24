"""Game-pipeline model and what-if on game outcomes (spec 5.7, phase P5).

Not implemented in this version. The model would take variant firmware bits,
shift them by the measured delivery latency, OR-merge them per accepted frame,
apply KillOnOffOn, the one-frame InGame delay, the Hold-body forgiveness, the
C1/C2 merge, an approximate lane FIFO and the judge windows, and would only be
trusted after it reproduces >= 97 % of the recorded judgements per note type
(spec 5.3.5).

Today `touch_trace replay --define/--threshold/--sheet` answers the firmware
half of a what-if exactly: which bits and edges the variant decides, frame by
frame, against the recorded firmware. Mapping that onto judgements is this
module's job.
"""


class NotImplementedYet(NotImplementedError):
    pass


def predict_judgements(*_args, **_kwargs):
    raise NotImplementedYet("the game-pipeline model (spec 5.7) is not implemented yet; "
                            "compare variant edges with `touch_trace replay` instead")
