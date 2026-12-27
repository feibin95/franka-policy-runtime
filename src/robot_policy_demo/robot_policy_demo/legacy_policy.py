"""Deterministic input fixture for the historical direct and guarded launchers."""


class LegacyPolicy:
    """Predict one chunk of relative movements from a measured position and goal."""

    def __init__(self, chunk_size=50):
        self.chunk_size = chunk_size

    def predict(self, position, target):
        """Move at most 0.5 m over the prediction, then pad with zero displacement."""
        error = target - position
        direction = 1 if error >= 0 else -1
        previous = position
        deltas = []
        for index in range(1, self.chunk_size + 1):
            distance = 0.5 * index / self.chunk_size
            next_x = target if distance >= abs(error) else position + direction * distance
            deltas.append(next_x - previous)
            previous = next_x
        return deltas

    def reset(self):
        """Match the LeRobot lifecycle. The rule policy has no history."""

    def predict_action_chunk(self, batch):
        """Return one batch of T single-axis relative actions, shaped [1, T, 1]."""
        position = batch['observation.state'][0]
        target = batch['observation.environment_state'][0]
        return [[[delta] for delta in self.predict(position, target)]]
