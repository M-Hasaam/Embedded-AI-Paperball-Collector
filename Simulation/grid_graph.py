"""The 3x3 graph: the car starts in one corner and drives to the goal in the other, finding its way round obstacles.

Click an edge to put an obstacle on it, click again to take it away (also while the car is driving). The car only learns about
an obstacle when it tries that edge. The rules it follows are in grid_route.py.

Run:  py -3.12 grid_graph.py        (or double-click GridGraph.bat)
"""
import math
import tkinter as tk

from grid_route import RouteBrain, all_edges, edge, edge_name, name

BG, CARD, CARD_HI, LINE = "#0d1117", "#161b22", "#21262d", "#30363d"
TEXT, MUTED, ACCENT = "#e6edf3", "#8b949e", "#2f81f7"
GOOD, WARN, BAD = "#3fb950", "#d29922", "#f85149"
BLOCK = "#f0883e"                 # the obstacle you put on an edge
FONT = "Segoe UI"

WIDTH, HEIGHT, MARGIN = 560, 560, 90
POINT_R = 20
CLICK_PX = 24                     # a click this close to an edge counts as a click on it
STEP_MS = 900                     # auto run: one edge every so often ...
RETRY_MS = 3000                   # ... and longer before a blocked edge is tried again, so a temporary obstacle can be taken away


class GraphWindow:
    def __init__(self, root):
        self.root = root
        self.brain = RouteBrain()
        self.obstacles = set()        # what is really on the edges; the car does not see this
        self.running, self._job, self._move = False, None, None
        root.title("Shortest path with penalties - 3x3 graph")
        root.configure(bg=BG)
        root.resizable(False, False)

        tk.Label(root, text="Click an edge to put an obstacle on it or take it away. The car only finds out when it tries it.",
                 bg=BG, fg=MUTED, font=(FONT, 10)).grid(row=0, column=0, columnspan=2, sticky="w", padx=14, pady=(12, 6))
        self.canvas = tk.Canvas(root, width=WIDTH, height=HEIGHT, bg=CARD, highlightthickness=1, highlightbackground=LINE,
                                cursor="hand2")
        self.canvas.grid(row=1, column=0, padx=(14, 8))
        self.canvas.bind("<Button-1>", lambda e: self.click(e.x, e.y))

        side = tk.Frame(root, bg=BG)
        side.grid(row=1, column=1, sticky="ns", padx=(0, 14))
        buttons = tk.Frame(side, bg=BG)
        buttons.pack(fill="x")
        self.step_button = self._button(buttons, "Step", self.step)
        self.run_button = self._button(buttons, "Run", self.run)
        for n, button in enumerate((self.step_button, self.run_button,
                                    self._button(buttons, "Back to start", self.back_to_start),
                                    self._button(buttons, "Forget what it learned", self.forget),
                                    self._button(buttons, "Remove all obstacles", self.clear_obstacles))):
            wide = 1 if n < 2 else 2
            row, column = (0, n) if n < 2 else (n - 1, 0)
            button.grid(row=row, column=column, columnspan=wide, sticky="ew", padx=2, pady=2)
        buttons.columnconfigure(0, weight=1, uniform="b")
        buttons.columnconfigure(1, weight=1, uniform="b")

        for colour, meaning in ((ACCENT, "planned route"), (BLOCK, "obstacle (yours)"),
                                (WARN, "penalty -1: blocked once"), (BAD, "permanent obstacle")):
            row = tk.Frame(side, bg=BG)
            row.pack(fill="x", pady=(8 if meaning == "planned route" else 1, 0))
            tk.Frame(row, bg=colour, width=18, height=6).pack(side="left", padx=(2, 8))
            tk.Label(row, text=meaning, bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left")

        self.status_var = tk.StringVar(master=root)
        tk.Label(side, textvariable=self.status_var, bg=BG, fg=TEXT, font=(FONT, 11, "bold"), wraplength=330, justify="left",
                 anchor="nw", height=3).pack(fill="x", pady=(12, 4))
        self.log = tk.Text(side, bg=CARD, fg=TEXT, width=50, height=8, wrap="word", highlightthickness=1,
                           highlightbackground=LINE, relief="flat", font=(FONT, 9), padx=6, pady=4, spacing3=3, state="disabled",
                           cursor="arrow")
        self.log.tag_configure("line", lmargin2=14)                  # the rest of a wrapped line is set in a little
        self.log.pack(fill="both", expand=True)
        tk.Frame(root, bg=BG, height=14).grid(row=2, column=0)
        self._plan()

    def _button(self, parent, text, command):
        return tk.Button(parent, text=text, command=command, bg=CARD_HI, fg=TEXT, activebackground=ACCENT,
                         activeforeground="#ffffff", relief="flat", bd=0, highlightthickness=0, cursor="hand2",
                         font=(FONT, 10), padx=10, pady=6)

    # -- geometry --
    def point(self, node):
        """Where a point of the grid is drawn: row 0 at the bottom."""
        gap_x = (WIDTH - 2 * MARGIN) / (self.brain.size - 1)
        gap_y = (HEIGHT - 2 * MARGIN) / (self.brain.size - 1)
        return MARGIN + node[0] * gap_x, HEIGHT - MARGIN - node[1] * gap_y

    def edge_at(self, x, y):
        """The edge a click at (x, y) means: close to its line and clear of the points."""
        best, nearest = None, CLICK_PX
        for pair in all_edges(self.brain.size):
            (ax, ay), (bx, by) = [self.point(node) for node in pair]
            along = ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / ((bx - ax) ** 2 + (by - ay) ** 2)
            clear = POINT_R / math.hypot(bx - ax, by - ay)
            if not clear < along < 1 - clear:
                continue
            away = math.hypot(x - (ax + along * (bx - ax)), y - (ay + along * (by - ay)))
            if away <= nearest:
                best, nearest = pair, away
        return best

    # -- what you can do --
    def click(self, x, y):
        pair = self.edge_at(x, y)
        if pair is not None:
            self.toggle(pair)

    def toggle(self, pair):
        self.obstacles ^= {pair}
        placed = "put on" if pair in self.obstacles else "taken off"
        self._say(f"Obstacle {placed} edge {edge_name(pair)}")
        self.draw()

    def step(self):
        """Try one edge."""
        if self._move is None:
            return
        self._say(self.brain.report(edge(self.brain.node, self._move.to) in self.obstacles))
        self._plan()

    def run(self):
        """Drive by itself; pressed again, pause."""
        if self.running:
            return self.pause()
        if self._move is None:
            return
        self.running = True
        self.run_button.configure(text="Pause")
        self._job = self.root.after(self.delay(), self._auto)

    def pause(self):
        self.running = False
        if self._job is not None:
            self.root.after_cancel(self._job)
            self._job = None
        self.run_button.configure(text="Run")

    def delay(self):
        """How long auto run waits before the next edge."""
        trying = self._move is not None and self._move.retry == edge(self.brain.node, self._move.to)
        return RETRY_MS if trying else STEP_MS

    def _auto(self):
        self._job = None
        self.step()
        if self.running and self._move is not None:
            self._job = self.root.after(self.delay(), self._auto)
        else:
            self.pause()

    def back_to_start(self):
        self.pause()
        self.brain.back_to_start()
        self._say("Car back on the start; it remembers the penalties and permanent obstacles")
        self._plan()

    def forget(self):
        self.pause()
        self.brain = RouteBrain()
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")
        self._say("Forgot everything it learned (your obstacles are still there)")
        self._plan()

    def clear_obstacles(self):
        self.obstacles = set()
        self._say("Removed all obstacles")
        self.draw()

    # -- showing it --
    def _say(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", ("\n" if self.log.get("1.0", "end-1c") else "") + text, "line")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _plan(self):
        """Ask for the next edge and show what the car is about to do."""
        self._move = self.brain.next_move()
        here = name(self.brain.node)
        if self._move is None:
            if self.brain.arrived:
                text = f"The car reached the goal in {self.brain.moves} moves."
            else:
                text = "Permanent obstacles cut every route: there is no way to the goal."
                self._say(text)
        else:
            way = " > ".join(name(node) for node in self._move.route)
            if self._move.retry is None:
                text = f"At {here}. Shortest route: {way}"
            else:
                label = edge_name(self._move.retry)
                trying = self._move.retry == edge(self.brain.node, self._move.to)
                text = (f"Every route is blocked. At {here}, {'trying it again' if trying else 'going back to try again'}: "
                        f"{label} (route {way})")
        self.status_var.set(text)
        self.draw()

    def draw(self):
        c = self.canvas
        c.delete("all")
        for pair in all_edges(self.brain.size):
            a, b = [self.point(node) for node in sorted(pair)]
            label = edge_name(pair)
            if pair in self.brain.permanent:
                colour, width, dash, note = BAD, 6, None, "✕ PERMANENT"
            elif pair in self.brain.suspects:
                colour, width, dash, note = WARN, 5, (10, 6), f"-1  (#{self.brain.suspects[pair]})"
            else:
                colour, width, dash, note = LINE, 5, None, ""
            c.create_line(*a, *b, fill=colour, width=width, dash=dash, tags=(f"edge-{label}",))
            middle = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            if note:
                upright = a[0] == b[0]
                x, y = (middle[0] + 18, middle[1] - 24) if upright else (middle[0], middle[1] - 24)
                c.create_text(x, y, text=note, fill=colour, font=(FONT, 10, "bold"), anchor="w" if upright else "center",
                              tags=(f"label-{label}",))
        if self._move is not None:
            for here, there in zip(self._move.route, self._move.route[1:]):
                c.create_line(*self.point(here), *self.point(there), fill=ACCENT, width=3, arrow="last", arrowshape=(30, 34, 8),
                              tags=("route",))
        for pair in self.obstacles:                 # on top: a block across the middle of the edge
            (ax, ay), (bx, by) = [self.point(node) for node in sorted(pair)]
            x, y = (ax + bx) / 2, (ay + by) / 2
            c.create_rectangle(x - 13, y - 13, x + 13, y + 13, fill=BLOCK, outline=BG, width=2,
                               tags=(f"obstacle-{edge_name(pair)}",))
        for row in range(self.brain.size):
            for col in range(self.brain.size):
                node = (col, row)
                x, y = self.point(node)
                ring = GOOD if node == self.brain.goal else MUTED
                c.create_oval(x - POINT_R, y - POINT_R, x + POINT_R, y + POINT_R, fill=BG, outline=ring, width=3)
                c.create_text(x, y, text=name(node), fill=TEXT, font=(FONT, 11, "bold"))
        for node, word, colour in ((self.brain.start, "START", MUTED), (self.brain.goal, "GOAL", GOOD)):
            x, y = self.point(node)
            c.create_text(x, y + (46 if node == self.brain.start else -46), text=word, fill=colour, font=(FONT, 11, "bold"))
        x, y = self.point(self.brain.node)
        c.create_oval(x - POINT_R - 8, y - POINT_R - 8, x + POINT_R + 8, y + POINT_R + 8, outline=ACCENT, width=3, tags=("car",))
        c.create_text(x - POINT_R - 14, y - POINT_R - 14, text="CAR", fill=ACCENT, font=(FONT, 10, "bold"), anchor="e",
                      tags=("car",))


def main():
    root = tk.Tk()
    GraphWindow(root)
    root.mainloop()


if __name__ == "__main__":
    main()
