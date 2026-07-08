"""
Embodied AI Rover — unified control application.

Orange Pi + USB webcam + Arduino Mega (Serial @ /dev/ttyACM0, 115200 baud).
Run with: streamlit run app.py
"""

from __future__ import annotations

import json
import logging
import os
import time
from dataclasses import dataclass, field
from datetime import datetime
from typing import Literal

import cv2
import numpy as np
import serial
import streamlit as st
from google import genai
from google.genai import types

# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

CAMERA_INDEX = int(os.getenv("ROVER_CAMERA_INDEX", "0"))
CAMERA_FLUSH_FRAMES = 5
SERIAL_PORT = os.getenv("ROVER_SERIAL_PORT", "/dev/ttyACM0")
SERIAL_BAUD = int(os.getenv("ROVER_SERIAL_BAUD", "115200"))
GEMINI_MODEL = os.getenv("ROVER_GEMINI_MODEL", "gemini-2.5-flash")
DRIVE_DURATION_SEC = float(os.getenv("ROVER_DRIVE_DURATION_SEC", "2.0"))
TURN_DURATION_SEC = float(os.getenv("ROVER_TURN_DURATION_SEC", "1.5"))

VALID_COMMANDS = frozenset({"GOTO_1", "GOTO_2", "GOTO_3"})
SERIAL_COMMANDS = frozenset({"GOTO_1", "GOTO_2", "GOTO_3", "HOME"})
ZoneCommand = Literal["GOTO_1", "GOTO_2", "GOTO_3"]

SYSTEM_INSTRUCTION = (
    "You are the vision subsystem of a wheeled rover. The camera faces the direction "
    "the rover drives — the bottom of the image is forward. "
    "Divide the image into 3 equal vertical columns: "
    "Zone 1 (left third), Zone 2 (center third), Zone 3 (right third). "
    "When the user asks to find or go to an object, identify which column contains "
    "that object (or the closest match). "
    "GOTO_1 = object is in the left column (rover will turn left). "
    "GOTO_2 = object is in the center column (rover will drive straight). "
    "GOTO_3 = object is in the right column (rover will turn right). "
    "Respond ONLY with a valid JSON object containing a single key 'command' with "
    "the value 'GOTO_1', 'GOTO_2', or 'GOTO_3'. Example: {\"command\": \"GOTO_2\"}"
)

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# RoverCamera
# ---------------------------------------------------------------------------


class RoverCameraError(Exception):
    """Raised when the webcam cannot capture or encode a frame."""


class RoverCamera:
    """Captures a single JPEG frame from the USB webcam, then releases the device."""

    def __init__(self, device_index: int = CAMERA_INDEX, flush_frames: int = CAMERA_FLUSH_FRAMES) -> None:
        self.device_index = device_index
        self.flush_frames = flush_frames

    def capture(self) -> bytes:
        """
        Open the camera, flush the buffer, capture one frame as JPEG bytes,
        and immediately release the hardware lock.
        """
        cap: cv2.VideoCapture | None = None
        try:
            cap = cv2.VideoCapture(self.device_index)
            if not cap.isOpened():
                raise RoverCameraError(
                    f"Webcam at index {self.device_index} is unavailable or disconnected."
                )

            for _ in range(self.flush_frames):
                cap.read()

            ret, frame = cap.read()
            if not ret or frame is None:
                raise RoverCameraError("Failed to read a frame from the webcam.")

            success, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
            if not success:
                raise RoverCameraError("Failed to encode frame as JPEG.")

            return encoded.tobytes()

        except RoverCameraError:
            raise
        except Exception as exc:  # noqa: BLE001 — surface unexpected OpenCV errors gracefully
            raise RoverCameraError(f"Unexpected camera error: {exc}") from exc
        finally:
            if cap is not None:
                cap.release()


# ---------------------------------------------------------------------------
# AIAgent
# ---------------------------------------------------------------------------


class AIAgentError(Exception):
    """Raised when Gemini returns an invalid or unparsable response."""


class AIAgent:
    """Vision-language agent that maps a scene + user query to a zone command."""

    def __init__(self, model: str = GEMINI_MODEL) -> None:
        self.model = model
        self.client = genai.Client()

    def get_zone_command(self, image_bytes: bytes, user_query: str) -> ZoneCommand:
        """
        Send the frame and user query to Gemini and return GOTO_1 | GOTO_2 | GOTO_3.
        """
        if not user_query.strip():
            raise AIAgentError("User query must not be empty.")

        try:
            response = self.client.models.generate_content(
                model=self.model,
                contents=[
                    types.Part.from_text(text=user_query.strip()),
                    types.Part.from_bytes(data=image_bytes, mime_type="image/jpeg"),
                ],
                config=types.GenerateContentConfig(
                    system_instruction=SYSTEM_INSTRUCTION,
                    response_mime_type="application/json",
                ),
            )
        except Exception as exc:  # noqa: BLE001 — API/network failures
            raise AIAgentError(f"Gemini API request failed: {exc}") from exc

        raw_text = (response.text or "").strip()
        if not raw_text:
            raise AIAgentError("Gemini returned an empty response.")

        try:
            payload = json.loads(raw_text)
        except json.JSONDecodeError as exc:
            raise AIAgentError(f"Gemini response is not valid JSON: {raw_text!r}") from exc

        command = payload.get("command")
        if command not in VALID_COMMANDS:
            raise AIAgentError(
                f"Invalid command {command!r}; expected one of {sorted(VALID_COMMANDS)}."
            )

        return command  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# SerialController
# ---------------------------------------------------------------------------


class SerialControllerError(Exception):
    """Raised when the Arduino serial link cannot be opened or written to."""


class SerialController:
    """Reliable serial transport to the Arduino Mega."""

    def __init__(self, port: str = SERIAL_PORT, baudrate: int = SERIAL_BAUD) -> None:
        self.port = port
        self.baudrate = baudrate
        self._connection: serial.Serial | None = None

    def connect(self) -> None:
        """Open the serial port if it is not already connected."""
        if self._connection is not None and self._connection.is_open:
            return

        try:
            self._connection = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=1,
                write_timeout=2,
            )
            # Allow the Mega to reset after USB enumeration before we transmit.
            self._connection.reset_input_buffer()
            self._connection.reset_output_buffer()
        except serial.SerialException as exc:
            self._connection = None
            raise SerialControllerError(
                f"Cannot open serial port {self.port!r} at {self.baudrate} baud: {exc}"
            ) from exc

    def disconnect(self) -> None:
        """Close the serial connection and release the port."""
        if self._connection is not None:
            try:
                if self._connection.is_open:
                    self._connection.close()
            except serial.SerialException as exc:
                logger.warning("Error while closing serial port: %s", exc)
            finally:
                self._connection = None

    def send_command(self, command: str) -> None:
        """Transmit a command string (e.g. 'GOTO_1' or 'HOME') terminated with a newline."""
        if command not in SERIAL_COMMANDS:
            raise SerialControllerError(f"Refusing to send unknown command: {command!r}")

        payload = f"{command}\n".encode("ascii")

        try:
            self.connect()
            assert self._connection is not None
            self._connection.write(payload)
            self._connection.flush()
        except serial.SerialException as exc:
            self.disconnect()
            raise SerialControllerError(
                f"Failed to transmit {command!r} on {self.port!r}: {exc}"
            ) from exc


# ---------------------------------------------------------------------------
# Pipeline orchestration
# ---------------------------------------------------------------------------


@dataclass
class PipelineLogEntry:
    timestamp: str
    level: str
    message: str


@dataclass
class PipelineResult:
    success: bool
    command: ZoneCommand | None = None
    image_bytes: bytes | None = None
    logs: list[PipelineLogEntry] = field(default_factory=list)


def _log(logs: list[PipelineLogEntry], level: str, message: str) -> None:
    entry = PipelineLogEntry(
        timestamp=datetime.now().strftime("%H:%M:%S"),
        level=level,
        message=message,
    )
    logs.append(entry)
    logger.log(
        logging.INFO if level == "INFO" else logging.ERROR,
        "[%s] %s",
        level,
        message,
    )


def run_pipeline(
    user_query: str,
    camera: RoverCamera,
    agent: AIAgent,
    serial_ctrl: SerialController,
) -> PipelineResult:
    """Execute Capture -> Gemini -> Serial in sequence with structured logging."""
    logs: list[PipelineLogEntry] = []

    # Step 1 — Capture
    _log(logs, "INFO", "Capturing image from webcam…")
    try:
        image_bytes = camera.capture()
        _log(logs, "INFO", f"Captured JPEG frame ({len(image_bytes):,} bytes).")
    except RoverCameraError as exc:
        _log(logs, "ERROR", f"Camera error: {exc}")
        return PipelineResult(success=False, logs=logs)

    # Step 2 — Gemini world model
    _log(logs, "INFO", f"Querying {GEMINI_MODEL} world model…")
    try:
        command = agent.get_zone_command(image_bytes, user_query)
        _log(logs, "INFO", f"Gemini selected zone command: {command}")
    except AIAgentError as exc:
        _log(logs, "ERROR", f"AI agent error: {exc}")
        return PipelineResult(success=False, image_bytes=image_bytes, logs=logs)

    # Step 3 — Serial to Arduino
    _log(logs, "INFO", f"Transmitting {command} to Arduino on {serial_ctrl.port}…")
    try:
        serial_ctrl.send_command(command)
        _log(logs, "INFO", f"Successfully sent {command} to Arduino Mega.")

        if command == "GOTO_2":
            _log(logs, "INFO", f"Driving forward for {DRIVE_DURATION_SEC:.1f}s…")
            time.sleep(DRIVE_DURATION_SEC)
        elif command in ("GOTO_1", "GOTO_3"):
            _log(logs, "INFO", f"Turning for {TURN_DURATION_SEC:.1f}s…")
            time.sleep(TURN_DURATION_SEC)

        serial_ctrl.send_command("HOME")
        _log(logs, "INFO", "Sent HOME — motors stopped.")
    except SerialControllerError as exc:
        _log(logs, "ERROR", f"Serial error: {exc}")
        return PipelineResult(
            success=False,
            command=command,
            image_bytes=image_bytes,
            logs=logs,
        )

    return PipelineResult(
        success=True,
        command=command,
        image_bytes=image_bytes,
        logs=logs,
    )


# ---------------------------------------------------------------------------
# Streamlit UI
# ---------------------------------------------------------------------------


def _init_session_state() -> None:
    defaults = {
        "history": [],
        "camera": RoverCamera(),
        "agent": AIAgent(),
        "serial_ctrl": SerialController(),
    }
    for key, value in defaults.items():
        if key not in st.session_state:
            st.session_state[key] = value


def _render_log_entry(entry: PipelineLogEntry) -> None:
    icon = {"INFO": "ℹ️", "ERROR": "❌"}.get(entry.level, "•")
    st.markdown(f"`{entry.timestamp}` {icon} **{entry.level}** — {entry.message}")


def main() -> None:
    st.set_page_config(
        page_title="Embodied AI Rover",
        page_icon="🤖",
        layout="wide",
        initial_sidebar_state="collapsed",
    )

    _init_session_state()

    st.title("Embodied AI Rover Control Panel")
    st.caption(
        "Capture → Gemini vision → zone command → Arduino Mega  "
        f"(`{SERIAL_PORT}` @ {SERIAL_BAUD} baud)"
    )

    col_input, col_action = st.columns([4, 1])

    with col_input:
        user_query = st.text_input(
            "Human instruction",
            placeholder='e.g. "Find something to quench my thirst"',
            label_visibility="collapsed",
        )

    with col_action:
        run_clicked = st.button("Execute Pipeline", type="primary", use_container_width=True)

    st.divider()

    status_col, preview_col = st.columns([1, 1])

    with status_col:
        st.subheader("Status & Logs")

    with preview_col:
        st.subheader("Last Captured Frame")

    preview_placeholder = preview_col.empty()
    log_placeholder = status_col.empty()

    if run_clicked:
        if not user_query.strip():
            st.warning("Please enter an instruction before running the pipeline.")
        else:
            with st.spinner("Running embodied AI pipeline…"):
                result = run_pipeline(
                    user_query=user_query,
                    camera=st.session_state.camera,
                    agent=st.session_state.agent,
                    serial_ctrl=st.session_state.serial_ctrl,
                )

            st.session_state.history.insert(0, result)

            with log_placeholder.container():
                for entry in result.logs:
                    _render_log_entry(entry)

            if result.image_bytes:
                arr = np.frombuffer(result.image_bytes, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is not None:
                    preview_placeholder.image(
                        cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
                        caption="Latest capture",
                        use_container_width=True,
                    )

            if result.success:
                st.success(f"Pipeline complete — rover commanded to **{result.command}**.")
            else:
                st.error("Pipeline failed. See logs above for details.")

    elif st.session_state.history:
        last = st.session_state.history[0]
        with log_placeholder.container():
            for entry in last.logs:
                _render_log_entry(entry)
        if last.image_bytes:
            arr = np.frombuffer(last.image_bytes, dtype=np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is not None:
                preview_placeholder.image(
                    cv2.cvtColor(frame, cv2.COLOR_BGR2RGB),
                    caption="Latest capture",
                    use_container_width=True,
                )
    else:
        log_placeholder.info("Ready. Enter an instruction and press **Execute Pipeline**.")
        preview_placeholder.info("No frame captured yet.")

    with st.expander("Run history"):
        if not st.session_state.history:
            st.write("No runs yet.")
        else:
            for idx, run in enumerate(st.session_state.history):
                status = "✅" if run.success else "❌"
                cmd = run.command or "—"
                st.markdown(f"**Run {idx + 1}** {status} → `{cmd}`")


if __name__ == "__main__":
    main()
