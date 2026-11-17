#!/usr/bin/env python3
"""
Robot Arm — the desktop app. Starts the server (app.py) and opens the dashboard in the
browser. Started again while it runs, it only opens the dashboard. Quit from the dashboard.
Works on Linux, Windows and macOS; make_shortcut.py puts an icon for it on the desktop.
"""
import os, sys, json, threading, time, traceback, urllib.request, webbrowser

HERE = os.path.dirname(os.path.abspath(__file__))
os.chdir(HERE)
sys.path.insert(0, HERE)
if sys.stdout is None:                     # started without a console (pythonw, desktop icon)
    sys.stdout = sys.stderr = open(os.path.join(HERE, "server_output.txt"), "w", encoding="utf-8")


def show_error(text):
    """A message box (or the console) — the app has no window of its own."""
    with open(os.path.join(HERE, "server_output.txt"), "a", encoding="utf-8") as f:
        f.write(text + "\n")
    try:
        import tkinter, tkinter.messagebox
        root = tkinter.Tk(); root.withdraw()
        tkinter.messagebox.showerror("Robot Arm", text)
    except Exception:
        print(text)


try:
    port = json.load(open(os.path.join(HERE, "settings.json"), encoding="utf-8"))["app"]["server_port"]
except Exception as e:
    show_error(f"settings.json could not be read: {e}")
    sys.exit(1)
URL = f"http://127.0.0.1:{port}/"

try:                                       # already running: just open the dashboard
    urllib.request.urlopen(URL + "status", timeout=1)
    webbrowser.open(URL)
    sys.exit(0)
except OSError:
    pass

try:
    import app
except Exception:
    show_error("The robot server could not start:\n\n" + traceback.format_exc(limit=3) +
               "\nMissing packages? Run:  pip install -r requirements.txt")
    sys.exit(1)


def open_when_ready():
    for _ in range(50):
        try:
            urllib.request.urlopen(URL + "status", timeout=1)
            break
        except OSError:
            time.sleep(0.2)
    webbrowser.open(URL)


threading.Thread(target=open_when_ready, daemon=True).start()
try:
    app.serve()
except Exception:
    show_error(f"The robot server stopped:\n\n{traceback.format_exc(limit=3)}\n"
               f"Is another program using port {port}? Change app.server_port in settings.json.")
