import csv
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

# Union of the parameters of all control modes; unused ones stay empty.
SEND_FIELDS = [
    "mode",
    "target_position",
    "target_velocity",
    "stiffness",
    "damping",
    "feedforward_torque",
    "velocity_limit",
    "torque_limit_ratio",
]
REPLY_FIELDS = ["status_code", "pos", "vel", "torq", "t_mos", "t_rotor"]
COLUMNS = (
    ["motor_id", "t_send"]
    + [f"send.{f}" for f in SEND_FIELDS]
    + ["t_reply"]
    + [f"reply.{f}" for f in REPLY_FIELDS]
)


class Logger:
    """
    Log each control command together with the motor state of its reply.

    The format follows the file extension: ``.parquet`` writes Parquet (requires
    ``pyarrow``), anything else writes CSV. Every row has the same columns
    (``COLUMNS``); parameters a control mode does not use are left empty.

    A reply is paired with the last command sent to the same motor if it arrives
    within ``timeout`` seconds. Commands without a reply in time and replies
    without a pending command are not logged.

    Args:
        path: Output file path.
        batch_size: Rows buffered before a Parquet batch is written.
        timeout: Maximum time in seconds between a command and its reply.
    """

    def __init__(
        self, path: str, batch_size: int = 1000, timeout: float = 0.005
    ) -> None:
        self._parquet = path.endswith(".parquet")
        self._batch_size = batch_size
        self._timeout = timeout
        self._rows: List[List[Any]] = []
        self._closed = False
        self._last_sent: Dict[int, Tuple[float, Dict[str, Any]]] = {}
        # Commands come from the user thread, replies from the polling thread.
        self._lock = threading.Lock()

        if self._parquet:
            try:
                import pyarrow as pa
                import pyarrow.parquet as pq
            except ImportError as e:
                raise ImportError(
                    "Parquet logging requires pyarrow: pip install damiao-motor[parquet]"
                ) from e
            self._pa = pa
            self._schema = pa.schema(
                [("motor_id", pa.int32()), ("t_send", pa.float64())]
                + [("send.mode", pa.string())]
                + [(f"send.{f}", pa.float64()) for f in SEND_FIELDS[1:]]
                + [("t_reply", pa.float64()), ("reply.status_code", pa.int32())]
                + [(f"reply.{f}", pa.float64()) for f in REPLY_FIELDS[1:]]
            )
            self._writer = pq.ParquetWriter(path, self._schema)
        else:
            self._file = open(path, "w", newline="")
            self._csv = csv.writer(self._file)
            self._csv.writerow(COLUMNS)

    def log_send(self, motor_id: int, t_send: float, send: Dict[str, Any]) -> None:
        """Remember a command; ``send`` holds ``mode`` and its parameters."""
        with self._lock:
            self._last_sent[motor_id] = (t_send, send)

    def discard(self, motor_id: int) -> None:
        """Drop the pending command of ``motor_id`` without logging it."""
        with self._lock:
            self._last_sent.pop(motor_id, None)

    def log_reply(
        self,
        motor_id: int,
        state: Dict[str, Any],
        timestamp: Optional[float] = None,
    ) -> None:
        """
        Write the pending command of ``motor_id`` together with the reply ``state``.

        ``timestamp`` is the receive time from the CAN interface. It is used only
        if it is wall-clock time (within 1 s of ``time.time()``); some interfaces
        such as gs_usb use a device clock instead.
        """
        now = time.time()
        t_reply = timestamp if timestamp and abs(timestamp - now) < 1.0 else now
        with self._lock:
            sent = self._last_sent.pop(motor_id, None)
            if sent is None or self._closed:
                return
            t_send, send = sent
            if t_reply - t_send > self._timeout:
                return
            row = (
                [motor_id, t_send]
                + [send.get(f) for f in SEND_FIELDS]
                + [t_reply]
                + [state.get(f) for f in REPLY_FIELDS]
            )
            if self._parquet:
                self._rows.append(row)
                if len(self._rows) >= self._batch_size:
                    self._flush()
            else:
                # None becomes an empty cell
                self._csv.writerow(["" if v is None else v for v in row])

    def _flush(self) -> None:
        if not self._rows:
            return
        columns = list(zip(*self._rows))
        table = self._pa.table(
            {name: list(col) for name, col in zip(COLUMNS, columns)},
            schema=self._schema,
        )
        self._writer.write_table(table)
        self._rows.clear()

    def close(self) -> None:
        """Write remaining rows and close the file."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._parquet:
                self._flush()
                self._writer.close()
            else:
                self._file.close()
