"""Display EGL-rendered MuJoCo frames without requiring a working GLX context."""
import tkinter as tk
from PIL import Image, ImageTk


class ImageViewer:
    def __init__(self, control=None):
        self.root = tk.Tk()
        self.root.title("轮足 PPO · Linux 仿真回放")
        self.root.resizable(False, False)
        self.open = True
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.label = tk.Label(self.root)
        self.label.pack()
        self.caption = tk.Label(self.root, text="正在加载策略…", font=("sans", 11),
                                wraplength=640, justify='left')
        self.caption.pack(padx=10, pady=8)
        self.photo = None
        self.control = control
        self.releases = {}
        if control is not None:
            self.root.bind('<KeyPress>', self._press)
            self.root.bind('<KeyRelease>', self._release)
            self.root.bind('<FocusOut>', self._focus_out)
            self.root.bind('<Button-1>', lambda event: self.root.focus_set())
            self.root.focus_set()

    def _press(self, event):
        key = event.keysym.lower()
        pending = self.releases.pop(key, None)
        if pending is not None:
            self.root.after_cancel(pending)
        self.control.press(key)

    def _release(self, event):
        key = event.keysym.lower()
        # X11 autorepeat sends release/press pairs; defer release until idle.
        def finish():
            self.releases.pop(key, None)
            self.control.release(key)
        self.releases[key] = self.root.after_idle(finish)

    def _focus_out(self, event):
        for pending in self.releases.values():
            self.root.after_cancel(pending)
        self.releases.clear()
        self.control.release_all()

    def poll(self):
        if self.open:
            self.root.update_idletasks()
            self.root.update()
        return self.open

    def show(self, frame, text):
        if not self.open:
            return False
        self.photo = ImageTk.PhotoImage(Image.fromarray(frame))
        self.label.configure(image=self.photo)
        self.caption.configure(text=text)
        return self.poll()

    def close(self):
        if self.open:
            self.open = False
            self.root.destroy()
