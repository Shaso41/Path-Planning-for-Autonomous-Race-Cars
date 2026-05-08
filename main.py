import customtkinter as ctk
import tkinter as tk
import numpy as np
import heapq
import time
import random
from typing import List, Tuple, Dict, Set, Optional

# Uygulama Teması
ctk.set_appearance_mode("Dark")
ctk.set_default_color_theme("blue")

Point = Tuple[int, int]

class AStarPathPlanner:
    def __init__(self, rows: int, cols: int):
        self.rows = rows
        self.cols = cols
        self.grid = np.zeros((rows, cols), dtype=int)
        self.DIRECTIONS = [(0, 1), (0, -1), (1, 0), (-1, 0), 
                           (1, 1), (1, -1), (-1, 1), (-1, -1)]

    def heuristic(self, node: Point, goal: Point) -> float:
        return float(np.linalg.norm(np.array(node) - np.array(goal)))

    def is_valid(self, node: Point) -> bool:
        r, c = node
        return 0 <= r < self.rows and 0 <= c < self.cols and self.grid[r, c] == 0

class PathPlanningApp(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title("A* Otonom Araç Rotalama")
        self.geometry("800x880")
        self.resizable(False, False)

        self.rows = 20
        self.cols = 20
        self.cell_size = 30
        
        self.start_node = (2, 2)
        self.goal_node = (17, 17)
        self.path = []
        self.planner = AStarPathPlanner(self.rows, self.cols)
        
        self.running = False
        self.delay = 0.05

        self.mode_var = ctk.StringVar(value="Engel Ekle")

        self._build_ui()
        self.draw_grid()

    def _build_ui(self):
        # Üst İstatistik Paneli
        self.stats_frame = ctk.CTkFrame(self, fg_color="transparent")
        self.stats_frame.pack(pady=10, padx=20, fill="x")
        
        self.lbl_title = ctk.CTkLabel(self.stats_frame, text="A* Otonom Araç Rotalama", font=("Arial", 20, "bold"))
        self.lbl_title.pack(side="left")

        self.lbl_stats = ctk.CTkLabel(self.stats_frame, text="Mesafe (G): ---   Taranan: 0   Açık Liste: 0", font=("Arial", 14))
        self.lbl_stats.pack(side="right")

        # Orta Canvas (Görselleştirme)
        self.canvas_frame = ctk.CTkFrame(self)
        self.canvas_frame.pack(pady=10, padx=20)
        
        self.canvas = tk.Canvas(self.canvas_frame, width=self.cols*self.cell_size, height=self.rows*self.cell_size, 
                                bg="#1e1e1e", highlightthickness=0)
        self.canvas.pack(padx=10, pady=10)
        self.canvas.bind("<B1-Motion>", self.on_canvas_drag)
        self.canvas.bind("<Button-1>", self.on_canvas_click)

        # Alt Kontrol Paneli
        self.controls_frame = ctk.CTkFrame(self, fg_color="transparent")
        self.controls_frame.pack(pady=10, padx=20, fill="x")

        # Mod Seçici Seçenekleri
        self.seg_button = ctk.CTkSegmentedButton(self.controls_frame, values=["Başlangıç Seç", "Hedef Seç", "Engel Ekle", "Engel Sil"], variable=self.mode_var)
        self.seg_button.grid(row=0, column=0, columnspan=2, padx=10, pady=5, sticky="ew")

        # Butonlar
        self.btn_run = ctk.CTkButton(self.controls_frame, text="Algoritmayı Çalıştır", command=self.run_algorithm)
        self.btn_run.grid(row=1, column=0, padx=10, pady=5, sticky="ew")

        self.btn_reset = ctk.CTkButton(self.controls_frame, text="Rotayı Sıfırla", command=self.reset_algorithm, fg_color="#B22222", hover_color="#8B0000")
        self.btn_reset.grid(row=1, column=1, padx=10, pady=5, sticky="ew")

        self.btn_clear = ctk.CTkButton(self.controls_frame, text="Tüm Engelleri Temizle", command=self.clear_grid)
        self.btn_clear.grid(row=2, column=0, padx=10, pady=5, sticky="ew")

        self.btn_random = ctk.CTkButton(self.controls_frame, text="Engelleri Rastgele Diz", command=self.randomize_obstacles)
        self.btn_random.grid(row=2, column=1, padx=10, pady=5, sticky="ew")

        # Hız Ayarı
        self.speed_frame = ctk.CTkFrame(self.controls_frame, fg_color="transparent")
        self.speed_frame.grid(row=3, column=0, columnspan=2, padx=10, pady=5, sticky="ew")
        
        self.lbl_speed = ctk.CTkLabel(self.speed_frame, text="Simülasyon Hızı:")
        self.lbl_speed.pack(side="left", padx=5)
        self.slider_speed = ctk.CTkSlider(self.speed_frame, from_=0.0, to=0.2, command=self.update_speed)
        self.slider_speed.set(0.05)
        self.slider_speed.pack(side="left", fill="x", expand=True)

        self.controls_frame.columnconfigure(0, weight=1)
        self.controls_frame.columnconfigure(1, weight=1)

    def draw_grid(self):
        self.canvas.delete("all")
        for r in range(self.rows):
            for c in range(self.cols):
                x0, y0 = c * self.cell_size, r * self.cell_size
                x1, y1 = x0 + self.cell_size, y0 + self.cell_size
                
                color = "#1e1e1e"
                if self.planner.grid[r, c] == 1:
                    color = "#4a4a4a" # Engel
                elif (r, c) == self.start_node:
                    color = "#2E8B57" # Başlangıç - Yeşil
                elif (r, c) == self.goal_node:
                    color = "#B22222" # Hedef - Kırmızı
                elif (r, c) in self.path:
                    color = "#1E90FF" # Bulunan Yol - Mavi

                self.canvas.create_rectangle(x0, y0, x1, y1, fill=color, outline="#333333")
                
                # Başlangıç ve hedef etiketleri
                if (r, c) == self.start_node:
                    self.canvas.create_text(x0 + self.cell_size/2, y0 + self.cell_size/2, text="B", fill="white", font=("Arial", 12, "bold"))
                elif (r, c) == self.goal_node:
                    self.canvas.create_text(x0 + self.cell_size/2, y0 + self.cell_size/2, text="H", fill="white", font=("Arial", 12, "bold"))

    def on_canvas_click(self, event):
        if self.running: return
        c = event.x // self.cell_size
        r = event.y // self.cell_size
        if not (0 <= r < self.rows and 0 <= c < self.cols): return
        
        mode = self.mode_var.get()
        if mode == "Engel Ekle":
            if (r, c) != self.start_node and (r, c) != self.goal_node:
                self.planner.grid[r, c] = 1
        elif mode == "Engel Sil":
             if (r, c) != self.start_node and (r, c) != self.goal_node:
                self.planner.grid[r, c] = 0
        elif mode == "Başlangıç Seç":
            if self.planner.grid[r, c] != 1 and (r, c) != self.goal_node:
                self.start_node = (r, c)
        elif mode == "Hedef Seç":
            if self.planner.grid[r, c] != 1 and (r, c) != self.start_node:
                self.goal_node = (r, c)
                
        self.path = [] # Yol varsa haritayı yenilerken çizgiyi kaldır
        self.draw_grid()

    def on_canvas_drag(self, event):
        if self.running: return
        c = event.x // self.cell_size
        r = event.y // self.cell_size
        if not (0 <= r < self.rows and 0 <= c < self.cols): return
        
        mode = self.mode_var.get()
        if mode == "Engel Ekle":
            if (r, c) != self.start_node and (r, c) != self.goal_node:
                self.planner.grid[r, c] = 1
                self.path = []
                self.draw_grid()
        elif mode == "Engel Sil":
            if (r, c) != self.start_node and (r, c) != self.goal_node:
                self.planner.grid[r, c] = 0
                self.path = []
                self.draw_grid()

    def reset_algorithm(self):
        if self.running: return
        self.path = []
        self.draw_grid()
        self.update_stats(0.0, 0, 0)

    def clear_grid(self):
        if self.running: return
        self.planner.grid = np.zeros((self.rows, self.cols), dtype=int)
        self.path = []
        self.draw_grid()
        self.update_stats(0, 0, 0)

    def randomize_obstacles(self):
        if self.running: return
        self.clear_grid()
        for r in range(self.rows):
            for c in range(self.cols):
                if (r, c) != self.start_node and (r, c) != self.goal_node and random.random() < 0.25:
                    self.planner.grid[r, c] = 1
        self.draw_grid()

    def update_speed(self, value):
        self.delay = 0.2 - value

    def update_stats(self, g_score_val, scanned, opened):
        self.lbl_stats.configure(text=f"Mesafe (G): {g_score_val:.1f}   Taranan: {scanned}   Açık Liste: {opened}")

    def color_cell(self, node: Point, color: str):
        if node == self.start_node or node == self.goal_node: return
        x0, y0 = node[1] * self.cell_size, node[0] * self.cell_size
        x1, y1 = x0 + self.cell_size, y0 + self.cell_size
        self.canvas.create_rectangle(x0, y0, x1, y1, fill=color, outline="#333333")
        self.update()

    def animate_car(self):
        if not self.path: return
        
        # Aracı temsil eden araba/daire şekli
        r, c = self.path[0]
        padding = 4
        x0, y0 = c * self.cell_size + padding, r * self.cell_size + padding
        x1, y1 = x0 + self.cell_size - padding*2, y0 + self.cell_size - padding*2
        car_id = self.canvas.create_oval(x0, y0, x1, y1, fill="#FFD700", outline="white", width=2)
        
        for step in self.path:
            r, c = step
            new_x0, new_y0 = c * self.cell_size + padding, r * self.cell_size + padding
            new_x1, new_y1 = new_x0 + self.cell_size - padding*2, new_y0 + self.cell_size - padding*2
            self.canvas.coords(car_id, new_x0, new_y0, new_x1, new_y1)
            self.update()
            time.sleep(0.05) # Aracın ilerleme animasyon hızı

    def run_algorithm(self):
        if self.running: return
        self.running = True
        self.path = []
        self.draw_grid()

        start = self.start_node
        goal = self.goal_node

        close_set: Set[Point] = set()
        came_from: Dict[Point, Point] = {}
        g_score: Dict[Point, float] = {start: 0.0}
        f_score: Dict[Point, float] = {start: self.planner.heuristic(start, goal)}
        
        open_heap: List[Tuple[float, Point]] = []
        heapq.heappush(open_heap, (f_score[start], start))
        
        while open_heap:
            current_f, current = heapq.heappop(open_heap)
            
            if current == goal:
                p = []
                curr = goal
                while curr in came_from:
                    p.append(curr)
                    curr = came_from[curr]
                p.append(start)
                self.path = p[::-1]
                self.draw_grid()
                self.update_stats(g_score[goal], len(close_set), len(open_heap))
                
                # Rota tamamlandığında arabayı hareket ettir
                self.animate_car()
                
                self.running = False
                return
                
            close_set.add(current)
            if current != start:
                self.color_cell(current, "#555233") 
            
            for dr, dc in self.planner.DIRECTIONS:
                neighbor = (current[0] + dr, current[1] + dc)
                
                if not self.planner.is_valid(neighbor): continue
                    
                move_cost = np.sqrt(dr**2 + dc**2)
                tentative_g_score = g_score[current] + move_cost
                
                if neighbor in close_set and tentative_g_score >= g_score.get(neighbor, float('inf')):
                    continue
                    
                if tentative_g_score < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.planner.heuristic(neighbor, goal)
                    heapq.heappush(open_heap, (f_score[neighbor], neighbor))
                    if neighbor != goal:
                        self.color_cell(neighbor, "#3b534d") 

            self.update_stats(g_score[current], len(close_set), len(open_heap))
            if self.delay > 0:
                time.sleep(self.delay)

        self.running = False
        print("Hedefe ulaşılamadı.")

if __name__ == "__main__":
    app = PathPlanningApp()
    app.mainloop()

