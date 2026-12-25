"""Offline V7 LML adaptation; inputs and outputs are already normalized/whitened.

No robot interface, coordinate conversion, sensing, or command verification is provided.
The caller must supply truthful timestamps and the feature of the executed command.
"""
from dataclasses import dataclass

import numpy as np


def _array(value, shape, name):
    try:
        a = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be numeric") from exc
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f"{name} must be finite with shape {shape}")
    return a.copy()


def _covariance(value, size, name, *, positive):
    a = _array(value, (size, size), name)
    if not np.allclose(a, a.T, rtol=1e-10, atol=1e-12):
        raise ValueError(f"{name} must be symmetric")
    a = (a + a.T) / 2
    eig = np.linalg.eigvalsh(a)
    if (eig[0] <= 0 if positive else eig[0] < -1e-12):
        raise ValueError(f"{name} must be {'positive definite' if positive else 'positive semidefinite'}")
    return a


def _time(value, name):
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite time") from exc
    if not np.isfinite(value):
        raise ValueError(f"{name} must be a finite time")
    return value


@dataclass(frozen=True)
class Prediction:
    """Immutable pre-update prediction and its externally supplied time metadata."""
    sequence: int
    decision_time: float
    available_at: float
    feature: tuple
    value: tuple


class OnlineLML:
    """Shared-covariance linear model, with one outstanding executed action.

    g0 (6,19), p0 and q (19,19) use normalized feature and whitened output
    coordinates. No implicit prior, sensor scales, time units, or physical units.
    Candidate evaluation is separate from recording the selected action.
    """
    FEATURES = 19
    OUTPUTS = 6

    def __init__(self, g0, p0, q):
        self._g0 = _array(g0, (self.OUTPUTS, self.FEATURES), "g0")
        self._p0 = _covariance(p0, self.FEATURES, "p0", positive=True)
        self._q = _covariance(q, self.FEATURES, "q", positive=False)
        self.reset()

    def reset(self):
        """Start an independent episode, discarding any pending observation."""
        self._g = self._g0.copy()
        self._p = self._p0.copy()
        self._pending = None
        self._last_arrival = None
        self._last_decision = None
        self._sequence = 0

    @property
    def mean(self):
        return self._g.copy()

    @property
    def covariance(self):
        return self._p.copy()

    @property
    def pending(self):
        return self._pending

    def predict(self, feature):
        """Evaluate a candidate without changing model or recording an action."""
        f = _array(feature, (self.FEATURES,), "feature")
        result = self._g @ f
        if not np.isfinite(result).all():
            raise ValueError("prediction is nonfinite")
        return result

    def record_prediction(self, feature, *, decision_time, available_at):
        """Record the selected action's prediction before its measurement exists.

        available_at must be the latest arrival among all inputs to this feature;
        metadata authenticity and clock synchronization are caller responsibilities.
        """
        if self._pending is not None:
            raise ValueError("an observation is already pending")
        decision = _time(decision_time, "decision_time")
        available = _time(available_at, "available_at")
        if available > decision:
            raise ValueError("feature contains information not yet available")
        if self._last_arrival is not None and decision < self._last_arrival:
            raise ValueError("decision predates the last received observation")
        if self._last_decision is not None and decision <= self._last_decision:
            raise ValueError("decision times must increase")
        f = _array(feature, (self.FEATURES,), "feature")
        yhat = self.predict(f)
        self._sequence += 1
        self._last_decision = decision
        self._pending = Prediction(self._sequence, decision, available,
                                   tuple(f), tuple(yhat))
        return self._pending

    def update(self, measurement, *, executed_feature, measured_at, arrived_at):
        """Consume a matched, later observation; failures leave the model unchanged.

        measured_at and arrived_at must share the decision clock domain. An altered
        executed command must be discarded rather than trained against a prediction
        for a different command.
        """
        if self._pending is None:
            raise ValueError("record a prediction before update")
        measured = _time(measured_at, "measured_at")
        arrived = _time(arrived_at, "arrived_at")
        if measured <= self._pending.decision_time or arrived < measured:
            raise ValueError("measurement must occur after decision and arrive after measurement")
        f = _array(executed_feature, (self.FEATURES,), "executed_feature")
        if not np.array_equal(f, np.asarray(self._pending.feature)):
            raise ValueError("executed feature does not match recorded prediction")
        y = _array(measurement, (self.OUTPUTS,), "measurement")
        with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
            prior = self._p + self._q
            v = prior @ f
            denominator = 1.0 + f @ v
            if not np.isfinite(denominator) or denominator <= 0:
                raise ValueError("invalid innovation variance")
            gain = v / denominator
            updated_g = self._g + np.outer(y - np.asarray(self._pending.value), gain)
            b = np.eye(self.FEATURES) - np.outer(gain, f)
            updated_p = b @ prior @ b.T + np.outer(gain, gain)
        if not np.isfinite(updated_g).all() or not np.isfinite(updated_p).all():
            raise ValueError("nonfinite update")
        updated_p = (updated_p + updated_p.T) / 2
        if np.linalg.eigvalsh(updated_p)[0] <= 0:
            raise ValueError("updated covariance is not positive definite")
        self._g, self._p = updated_g, updated_p
        prediction = self._pending
        self._pending = None
        self._last_arrival = arrived
        return prediction

    def discard_pending(self):
        """Discard an unpaired/invalid observation without modifying the model."""
        if self._pending is None:
            raise ValueError("no pending prediction")
        self._pending = None
