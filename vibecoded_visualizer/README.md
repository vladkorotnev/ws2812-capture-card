# Ring visualizer

Connect the Pico over USB and open a terminal in `vibecoded_visualizer`.
Use Python 3.10 or newer.

**Pro Tip**

As of now this specific folder was one-shot with an LLM. Don't ask the maintainer about how it works for they don't know either. It just worked first try. The protocol might be easier to understand via the [human-written renderer](../renderer/) instead.

**Linux and macOS**

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python visualizer.py --list-ports
```

**Windows PowerShell**

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe visualizer.py --list-ports
```

Run the command for your OS with the device name from the list.

| OS | Example |
| --- | --- |
| Linux | `python visualizer.py /dev/ttyACM0` |
| macOS | `python visualizer.py /dev/cu.usbmodem101` |
| Windows | `.\.venv\Scripts\python.exe visualizer.py COM3` |

Open [the ring](http://127.0.0.1:8000/) in a browser on the same computer.
The ring starts white and updates when Python receives a complete frame.
Press Ctrl+C in the terminal to stop the server and release the serial port.

Use `--http-port 8080` to change the local port or `--baud` to override the
default serial rate of 115200. The Pico firmware uses USB CDC.
