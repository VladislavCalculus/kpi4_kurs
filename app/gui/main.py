"""Desktop runner for the trajectory module. All distances are local metres."""
import math
import tkinter as tk
from pathlib import Path
import sys

try:
    import customtkinter as ctk
except ModuleNotFoundError:
    raise SystemExit('Встановіть залежності: python -m pip install -r app/gui/requirements.txt')

from simulation import Config, Simulation

BG = '#f8f9fa'
PANEL = '#ffffff'
CARD = '#ffffff'
BORDER = '#dee2e6'
TEXT = '#212529'
MUTED = '#6c757d'
MINT = '#0d6efd'
BLUE = '#0d6efd'
AMBER = '#dc3545'
DANGER = '#dc3545'

ctk.set_appearance_mode('light')
ctk.set_default_color_theme('blue')


class App(ctk.CTk):
    def __init__(self):
        super().__init__()
        self.title('Траєкторія — симулятор')
        self.geometry('1360x880')
        self.minsize(1050, 720)
        self.configure(fg_color=BG)
        self.protocol('WM_DELETE_WINDOW', self._close)
        self.sim = None
        self.running = False
        self.after_id = None
        self.last_state = None
        self.path = []
        self.fields = {}
        self.placement = tk.StringVar(value='A · Старт')
        self.playback = tk.StringVar(value='1×')
        self.status_text = tk.StringVar(value='Готово до запуску')
        self.error_text = tk.StringVar(value='')
        self.time_text = tk.StringVar(value='0.00 с')
        self.error_metric = tk.StringVar(value='0.00 м')
        self.distance_text = tk.StringVar(value='140.0 м')
        self.details_text = tk.StringVar(value='Позиція:  −70.0 / 0.0 м     ·     Швидкість:  0.0 м/с')
        self._build()
        self.after(100, self._draw)

    def _label(self, parent, text, size=12, color=TEXT, weight='normal', **kwargs):
        return ctk.CTkLabel(parent, text=text, text_color=color,
                            font=ctk.CTkFont(family='Helvetica', size=size, weight=weight), **kwargs)

    def _button(self, parent, text, command, primary=False, **kwargs):
        return ctk.CTkButton(parent, text=text, command=command, height=38, corner_radius=6,
            fg_color=MINT if primary else '#6c757d', hover_color='#0b5ed7' if primary else '#5c636a',
            text_color='#ffffff',
            font=ctk.CTkFont(family='Helvetica', size=12), **kwargs)

    def _build(self):
        self.grid_rowconfigure(1, weight=1)
        self.grid_columnconfigure(1, weight=1)
        header = ctk.CTkFrame(self, fg_color=BG, height=75, corner_radius=0)
        header.grid(row=0, column=0, columnspan=2, sticky='ew', padx=28, pady=(14, 0))
        header.grid_columnconfigure(0, weight=1)
        self._label(header, 'Симулятор траєкторії', 23, TEXT, 'bold').grid(row=0, column=0, sticky='w')
        self._label(header, 'Демонстрація модуля корекції', 12, MUTED).grid(row=1, column=0, sticky='w', pady=(2, 10))
        self._label(header, 'Модель A → Б', 12, MUTED).grid(row=1, column=1, sticky='e')

        sidebar = ctk.CTkScrollableFrame(self, width=300, fg_color=PANEL, corner_radius=6,
                                          border_width=1, border_color=BORDER,
                                          scrollbar_button_color='#adb5bd')
        sidebar.grid(row=1, column=0, sticky='ns', padx=(24, 10), pady=(0, 22))
        sidebar.grid_columnconfigure(0, weight=1)
        self._label(sidebar, 'Параметри сценарію', 17, TEXT, 'bold').grid(row=0, column=0, sticky='w', padx=14, pady=(16, 2))
        self._label(sidebar, 'Задайте умови польоту', 12, MUTED).grid(row=1, column=0, sticky='w', padx=14, pady=(0, 14))
        body = ctk.CTkFrame(sidebar, fg_color='transparent')
        body.grid(row=2, column=0, sticky='ew', padx=14)
        body.grid_columnconfigure((0, 1), weight=1)
        self._section(body, 0, 'Точки маршруту')
        self._field(body, 1, 0, 'A · схід, м', 'start_east', '-70')
        self._field(body, 1, 1, 'A · північ, м', 'start_north', '0')
        self._field(body, 2, 0, 'Б · схід, м', 'goal_east', '70')
        self._field(body, 2, 1, 'Б · північ, м', 'goal_north', '0')
        self._section(body, 3, 'Рух і модуль')
        self._field(body, 4, 0, 'Швидкість, м/с', 'speed', '8')
        self._field(body, 4, 1, 'Макс., м/с', 'max_speed', '12')
        self._field(body, 5, 0, 'Радіус цілі, м', 'reach_radius', '3')
        self._field(body, 5, 1, 'Відгук, с', 'response_seconds', '0.5')
        self._section(body, 6, 'Середовище')
        self._field(body, 7, 0, 'Вітер →, м/с', 'wind_east', '0')
        self._field(body, 7, 1, 'Вітер ↑, м/с', 'wind_north', '2')
        self._field(body, 8, 0, 'Шум GPS ±, м', 'gps_noise', '0')
        self._field(body, 8, 1, 'Seed', 'seed', '42')
        self._button(body, 'Застосувати вітер', self._apply_wind).grid(row=9, column=0, columnspan=2, sticky='ew', pady=(7, 4))
        self._section(body, 10, 'Подія: порив')
        self._field(body, 11, 0, 'Порив →, м/с', 'gust_east', '0')
        self._field(body, 11, 1, 'Порив ↑, м/с', 'gust_north', '3')
        self._button(body, 'Додати порив', self._gust).grid(row=12, column=0, columnspan=2, sticky='ew', pady=(7, 4))
        self._label(body, 'Порив поступово згасає за моделлю.', 10, MUTED, wraplength=245, justify='left').grid(row=13, column=0, columnspan=2, sticky='w', pady=(1, 12))
        self._label(body, 'Спрощена горизонтальна модель: крен і висота не моделюються.',
                    10, MUTED, wraplength=245, justify='left').grid(row=14, column=0, columnspan=2, sticky='w', pady=(0, 14))

        right = ctk.CTkFrame(self, fg_color='transparent')
        right.grid(row=1, column=1, sticky='nsew', padx=(10, 24), pady=(0, 22))
        right.grid_columnconfigure(0, weight=1)
        right.grid_rowconfigure(2, weight=1)
        bar = ctk.CTkFrame(right, fg_color='transparent')
        bar.grid(row=0, column=0, sticky='ew', pady=(0, 10))
        bar.grid_columnconfigure(0, weight=1)
        self._label(bar, 'Маршрут A — Б', 16, TEXT, 'bold').grid(row=0, column=0, sticky='w')
        self.badge = ctk.CTkLabel(bar, textvariable=self.status_text, text_color='#495057',
                                  fg_color='#e9ecef', corner_radius=6, height=28,
                                  font=ctk.CTkFont(size=11))
        self.badge.grid(row=0, column=1, sticky='e', ipadx=10)
        instructions = ctk.CTkFrame(right, fg_color=CARD, corner_radius=6, height=52,
                                     border_width=1, border_color=BORDER)
        instructions.grid(row=1, column=0, sticky='ew', pady=(0, 10))
        instructions.grid_columnconfigure(0, weight=1)
        self._label(instructions, 'Клікніть на мапі, щоб встановити точку', 12, TEXT).grid(row=0, column=0, sticky='w', padx=14, pady=9)
        ctk.CTkSegmentedButton(instructions, values=['A · Старт', 'Б · Ціль'], variable=self.placement,
            selected_color='#cfe2ff', selected_hover_color='#b6d4fe', unselected_color='#f8f9fa',
            unselected_hover_color='#e9ecef', fg_color='#dee2e6', text_color=TEXT,
            font=ctk.CTkFont(size=11)).grid(row=0, column=1, padx=10, pady=7)
        map_frame = ctk.CTkFrame(right, fg_color=PANEL, corner_radius=6, border_width=1, border_color=BORDER)
        map_frame.grid(row=2, column=0, sticky='nsew')
        map_frame.grid_columnconfigure(0, weight=1)
        map_frame.grid_rowconfigure(0, weight=1)
        self.canvas = tk.Canvas(map_frame, bg='#ffffff', highlightthickness=0, bd=0)
        self.canvas.grid(row=0, column=0, sticky='nsew', padx=2, pady=2)
        self.canvas.bind('<Configure>', lambda _: self._draw())
        self.canvas.bind('<Button-1>', self._map_click)
        self.canvas.bind('<B1-Motion>', self._map_click)

        metrics = ctk.CTkFrame(right, fg_color='transparent')
        metrics.grid(row=3, column=0, sticky='ew', pady=(12, 0))
        metrics.grid_columnconfigure((0, 1, 2), weight=1, uniform='metrics')
        self._metric(metrics, 0, 'Час', self.time_text, 'симуляції')
        self._metric(metrics, 1, 'Відхилення', self.error_metric, 'від лінії маршруту')
        self._metric(metrics, 2, 'До цілі', self.distance_text, 'по прямій')
        footer = ctk.CTkFrame(right, fg_color='transparent')
        footer.grid(row=4, column=0, sticky='ew', pady=(12, 0))
        footer.grid_columnconfigure(4, weight=1)
        self.start_button = self._button(footer, 'Почати', self._start, primary=True, width=135)
        self.start_button.grid(row=0, column=0, padx=(0, 8))
        self._button(footer, 'Скинути', self._reset, width=125).grid(row=0, column=1, padx=(0, 12))
        self._label(footer, 'Швидкість', 11, MUTED).grid(row=0, column=2, padx=(0, 8))
        ctk.CTkSegmentedButton(footer, values=['1×', '2×', '5×'], variable=self.playback,
            selected_color='#cfe2ff', selected_hover_color='#b6d4fe', unselected_color='#e9ecef',
            unselected_hover_color='#dee2e6', fg_color='#dee2e6', text_color=TEXT,
            font=ctk.CTkFont(size=11)).grid(row=0, column=3)
        self._label(footer, '2D-модель · статус за GPS', 10, MUTED).grid(row=0, column=4, sticky='e')
        self._label(right, '', 11, MUTED, textvariable=self.details_text, anchor='w').grid(row=5, column=0, sticky='ew', pady=(8, 0))
        self._label(right, '', 11, DANGER, textvariable=self.error_text, anchor='w', wraplength=750).grid(row=6, column=0, sticky='ew', pady=(2, 0))

    def _section(self, parent, row, title):
        frame = ctk.CTkFrame(parent, fg_color='transparent')
        frame.grid(row=row, column=0, columnspan=2, sticky='ew', pady=(12, 6))
        self._label(frame, title, 12, TEXT, 'bold').pack(side='left')

    def _field(self, parent, row, column, label, key, value):
        frame = ctk.CTkFrame(parent, fg_color='transparent')
        frame.grid(row=row, column=column, sticky='ew', padx=(0, 7) if column == 0 else (7, 0), pady=4)
        frame.grid_columnconfigure(0, weight=1)
        self._label(frame, label, 10, MUTED, anchor='w').grid(row=0, column=0, sticky='ew', pady=(0, 3))
        entry = ctk.CTkEntry(frame, height=34, corner_radius=6, fg_color='#ffffff',
                             border_color=BORDER, text_color=TEXT, font=ctk.CTkFont(size=12))
        entry.grid(row=1, column=0, sticky='ew')
        entry.insert(0, value)
        self.fields[key] = entry
        if key in ('start_east', 'start_north', 'goal_east', 'goal_north'):
            entry.bind('<Return>', lambda _: self._redraw_from_fields())
            entry.bind('<FocusOut>', lambda _: self._redraw_from_fields())

    def _metric(self, parent, column, title, variable, hint):
        card = ctk.CTkFrame(parent, fg_color=PANEL, corner_radius=6, border_width=1, border_color=BORDER)
        card.grid(row=0, column=column, sticky='ew', padx=(0, 5) if column == 0 else (5, 0) if column == 2 else 5)
        self._label(card, title, 10, MUTED, 'bold').pack(anchor='w', padx=15, pady=(11, 1))
        ctk.CTkLabel(card, textvariable=variable, text_color=TEXT, font=ctk.CTkFont(size=22, weight='bold')).pack(anchor='w', padx=15)
        self._label(card, hint, 10, MUTED).pack(anchor='w', padx=15, pady=(0, 10))

    def _value(self, key):
        text = self.fields[key].get().strip().replace(',', '.')
        try:
            value = float(text)
        except ValueError as exc:
            raise ValueError('Усі поля мають містити числа.') from exc
        if not math.isfinite(value):
            raise ValueError('Значення мають бути скінченними числами.')
        return value

    def _point(self, key):
        return self._value(key + '_east'), self._value(key + '_north')

    def _config(self):
        a, b = self._point('start'), self._point('goal')
        speed, maximum = self._value('speed'), self._value('max_speed')
        reach, response = self._value('reach_radius'), self._value('response_seconds')
        we, wn, noise, seed = (self._value(k) for k in ('wind_east', 'wind_north', 'gps_noise', 'seed'))
        if any(abs(x) > 200 for x in (*a, *b)):
            raise ValueError('Точки A і Б мають бути в межах мапи: від −200 до 200 м.')
        if math.dist(a, b) < 5:
            raise ValueError('Відстань між A і Б має бути не менше 5 м.')
        if not 0.5 <= speed <= 30 or not speed <= maximum <= 40:
            raise ValueError('Швидкість: 0,5–30 м/с; максимум має бути не меншим за неї та не більшим за 40 м/с.')
        if not 1 <= reach <= 20 or not 0.1 <= response <= 5:
            raise ValueError('Радіус цілі: 1–20 м; відгук: 0,1–5 с.')
        if abs(we) > 15 or abs(wn) > 15 or not 0 <= noise <= 3:
            raise ValueError('Вітер: ±15 м/с; шум GPS: 0–3 м.')
        if seed != int(seed) or not 0 <= seed <= 4294967295:
            raise ValueError('Seed має бути цілим числом від 0 до 4294967295.')
        return Config(*a, *b, speed, maximum, reach, we, wn, noise, response, int(seed))

    def _start(self):
        self.error_text.set('')
        if self.running:
            self.running = False
            if self.after_id:
                self.after_cancel(self.after_id)
                self.after_id = None
            self.start_button.configure(text='Продовжити')
            self.status_text.set('Пауза')
            return
        if self.sim and self.last_state and self.last_state.status == 3:
            self.error_text.set('Маршрут завершено. Натисніть «Скинути», щоб запустити знову.')
            return
        if not self.sim:
            try:
                config = self._config()
                self.sim = Simulation(config)
                self.last_state = self.sim.state()
                self.path = [(self.last_state.east, self.last_state.north)]
                self._lock_scenario(True)
            except (ValueError, RuntimeError) as exc:
                self.error_text.set(str(exc))
                return
        self.running = True
        self.start_button.configure(text='Пауза')
        self._tick()

    def _tick(self):
        self.after_id = None
        if not self.running or not self.sim:
            return
        try:
            for _ in range({'1×': 1, '2×': 2, '5×': 5}[self.playback.get()]):
                self.last_state = self.sim.step()
                self.path.append((self.last_state.east, self.last_state.north))
                if self.last_state.status == 3 or self.last_state.time_s >= 180:
                    self.running = False
                    break
            self._update_metrics()
            self._draw()
            if self.last_state.status == 3:
                self.status_text.set('Цілі досягнуто')
                self.start_button.configure(text='Почати')
            elif not self.running:
                self.status_text.set('Час вичерпано')
                self.start_button.configure(text='Почати')
                self.error_text.set('Модель не досягла цілі за 180 с. Змініть умови та скиньте сценарій.')
            else:
                self.after_id = self.after(50, self._tick)
        except (ValueError, RuntimeError) as exc:
            self.running = False
            self.start_button.configure(text='Почати')
            self.status_text.set('Помилка')
            self.error_text.set(str(exc))

    def _reset(self):
        self.running = False
        if self.after_id:
            self.after_cancel(self.after_id)
            self.after_id = None
        if self.sim:
            self.sim.close()
            self.sim = None
        self._lock_scenario(False)
        self.last_state = None
        self.path = []
        self.start_button.configure(text='Почати')
        self.status_text.set('Готово до запуску')
        self.error_text.set('')
        self.time_text.set('0.00 с')
        self.error_metric.set('0.00 м')
        self._redraw_from_fields()

    def _apply_wind(self):
        try:
            east, north = self._value('wind_east'), self._value('wind_north')
            if abs(east) > 15 or abs(north) > 15:
                raise ValueError('Компоненти вітру мають бути від −15 до 15 м/с.')
            if self.sim:
                self.sim.set_wind(east, north)
            self.error_text.set('')
        except ValueError as exc:
            self.error_text.set(str(exc))

    def _lock_scenario(self, locked):
        for key in ('start_east', 'start_north', 'goal_east', 'goal_north',
                    'speed', 'max_speed', 'reach_radius', 'response_seconds', 'gps_noise', 'seed'):
            self.fields[key].configure(state='disabled' if locked else 'normal')

    def _gust(self):
        try:
            if not self.sim or not self.running:
                raise ValueError('Порив можна додати під час руху.')
            self.sim.gust(self._value('gust_east'), self._value('gust_north'))
            self.error_text.set('')
        except ValueError as exc:
            self.error_text.set(str(exc))

    def _update_metrics(self):
        s = self.last_state
        self.time_text.set(f'{s.time_s:.2f} с')
        self.error_metric.set(f'{s.cross_track:+.2f} м')
        self.distance_text.set(f'{s.distance_to_goal:.1f} м')
        self.details_text.set(f'Позиція E / N:  {s.east:.1f} / {s.north:.1f} м     ·     '
                              f'Швидкість:  {math.hypot(s.velocity_east, s.velocity_north):.1f} м/с'
                              f'     ·     Макс. відхилення:  {s.max_cross_track:.2f} м')
        if self.running:
            self.status_text.set('Корекція' if s.status == 2 else 'На маршруті')

    def _geometry(self):
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        side = max(1, min(width - 100, height - 100))
        return (width - side) / 2, (height - side) / 2, side

    def _coords(self, east, north):
        left, top, side = self._geometry()
        return left + (east + 200) * side / 400, top + (200 - north) * side / 400

    def _map_click(self, event):
        if self.sim:
            self.error_text.set('Скиньте сценарій перед зміною точок.')
            return
        left, top, side = self._geometry()
        if not (left <= event.x <= left + side and top <= event.y <= top + side):
            return
        east = round((event.x - left) * 400 / side - 200, 1)
        north = round(200 - (event.y - top) * 400 / side, 1)
        key = 'start' if self.placement.get().startswith('A') else 'goal'
        for suffix, value in (('_east', east), ('_north', north)):
            entry = self.fields[key + suffix]
            entry.delete(0, 'end')
            entry.insert(0, f'{value:.1f}')
        self.error_text.set('')
        self._redraw_from_fields()

    def _redraw_from_fields(self):
        if not self.sim:
            try:
                a, b = self._point('start'), self._point('goal')
                self.distance_text.set(f'{math.dist(a, b):.1f} м')
                self.details_text.set(f'Позиція E / N:  {a[0]:.1f} / {a[1]:.1f} м     ·     Швидкість:  0.0 м/с')
            except ValueError:
                pass
        self._draw()

    def _draw(self):
        if not hasattr(self, 'canvas') or not self.canvas.winfo_exists():
            return
        c = self.canvas
        c.delete('all')
        left, top, side = self._geometry()
        if side <= 1:
            return
        for n in range(-200, 201, 50):
            x, y = self._coords(n, n)
            color = '#adb5bd' if n == 0 else '#e9ecef'
            c.create_line(x, top, x, top + side, fill=color, width=1)
            c.create_line(left, y, left + side, y, fill=color, width=1)
            if n % 100 == 0:
                c.create_text(x, top + side + 17, text=str(n), fill=MUTED, font=('Helvetica', 10))
                c.create_text(left - 23, y, text=str(n), fill=MUTED, font=('Helvetica', 10))
        c.create_rectangle(left, top, left + side, top + side, outline='#adb5bd')
        c.create_text(left, 18, anchor='w', text='Локальна сітка, м', fill=MUTED, font=('Helvetica', 10))
        c.create_text(left + side, 18, anchor='e', text='N ↑     E →', fill=MUTED, font=('Helvetica', 10))
        try:
            a, b = self._point('start'), self._point('goal')
        except ValueError:
            return
        ax, ay = self._coords(*a)
        bx, by = self._coords(*b)
        c.create_line(ax, ay, bx, by, fill='#6c757d', width=2, dash=(5, 6))
        if len(self.path) > 1:
            coordinates = [p for point in self.path for p in self._coords(*point)]
            c.create_line(*coordinates, fill=MINT, width=3, smooth=False)
        c.create_oval(ax - 5, ay - 5, ax + 5, ay + 5, fill=BLUE, outline='')
        c.create_text(ax + 10, ay - 12, text='A', fill=BLUE, font=('Helvetica', 11, 'bold'), anchor='w')
        c.create_oval(bx - 10, by - 10, bx + 10, by + 10, outline=AMBER, width=2)
        c.create_oval(bx - 3, by - 3, bx + 3, by + 3, fill=AMBER, outline='')
        c.create_text(bx + 14, by - 12, text='Б', fill=AMBER, font=('Helvetica', 11, 'bold'), anchor='w')
        position = (self.last_state.east, self.last_state.north) if self.last_state else a
        x, y = self._coords(*position)
        if self.last_state and math.hypot(self.last_state.velocity_east, self.last_state.velocity_north) > 0.1:
            angle = math.atan2(-self.last_state.velocity_north, self.last_state.velocity_east)
        else:
            angle = math.atan2(-(b[1] - a[1]), b[0] - a[0]) if a != b else 0
        points = []
        for offset, radius in ((0, 12), (2.55, 9), (-2.55, 9)):
            points.extend((x + radius * math.cos(angle + offset), y + radius * math.sin(angle + offset)))
        c.create_oval(x - 17, y - 17, x + 17, y + 17, outline='#9ec5fe')
        c.create_polygon(*points, fill=MINT, outline='#084298', width=1)
        c.create_text(left, top + side + 38, anchor='w', text='─ ─  Заплановано     ━  Фактичний шлях', fill=MUTED, font=('Helvetica', 10))

    def _close(self):
        if self.after_id:
            self.after_cancel(self.after_id)
        if self.sim:
            self.sim.close()
        self.destroy()


if __name__ == '__main__':
    App().mainloop()
