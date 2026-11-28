import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

RAIN_BLUE = (64, 160, 255)  # the rain following distance: every bar lit, in blue
JAM_ORANGE = (255, 115, 0)  # a traffic jam ahead's relaxed distance: its bars in orange


class LongIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._icons = [(self._texture('car', 40, 31), 96), (self._texture('distance_1', 33, 8), 123),
                   (self._texture('distance_2', 40, 9), 138), (self._texture('distance_3', 48, 10), 155)]
    self._lit_filters = [FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps) for _ in self._icons]
    self._alpha_filter = FirstOrderFilter(np.zeros(2), 0.05, 1 / gui_app.target_fps)
    self._status = StatusFade(0.1)
    self._txt_speed_dial = self._texture('speed_dial', 56, 48)
    self._should_draw = self._has_lead = False
    self._rain_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._jam_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)

  @staticmethod
  def _texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_has_lead(self, has_lead: bool):
    self._has_lead = has_lead

  def _render(self, rect: rl.Rectangle) -> None:
    long = ui_state.has_longitudinal_control
    dial_alpha, icons_alpha = self._alpha_filter.update(np.array([not long, long]) * self._should_draw).tolist()
    # sunnypilot: MADS lateral-only doesn't drive longitudinal, so the bars stay dimmed
    disengaged = self._status.weight(UIStatus.DISENGAGED) + self._status.weight(UIStatus.LAT_ONLY)
    dial_rect = rl.Rectangle(rect.x - 2, rect.y, rect.width, rect.height)
    self._draw_centered(self._txt_speed_dial, dial_rect, 120, (0.9 - (0.9 - DIMMED_ICON_ALPHA) * disengaged) * dial_alpha)

    live = ui_state.started and ui_state.received_since_started('selfdriveState')
    personality = ui_state.sm['selfdriveState'].personality.raw if live else ui_state.personality_param
    # the rain distance sits one step past relaxed; a traffic jam ahead's is relaxed (selfdriveState already says so)
    rain_mode = live and ui_state.sm.alive['selfdriveStateIC'] and ui_state.sm['selfdriveStateIC'].rainMode
    jam_ahead = live and ui_state.sm.alive['selfdriveStateIC'] and ui_state.sm['selfdriveStateIC'].jamAheadMode and not rain_mode
    rain = self._rain_filter.update(float(rain_mode))
    jam = self._jam_filter.update(float(jam_ahead))
    if rain_mode:
      personality = 2
    lit_alpha = 0.9 + (0.63 - 0.9) * disengaged
    for i, ((txt, y), f) in enumerate(zip(self._icons, self._lit_filters, strict=True)):
      lit = f.update(self._has_lead if i == 0 else i <= personality + 1)
      rain_tint, jam_tint = (rain * lit, jam * lit) if i > 0 else (0., 0.)
      self._draw_centered(txt, rect, y, (0.35 + (lit_alpha - 0.35) * lit) * icons_alpha, rain_tint, jam_tint)

  @staticmethod
  def _draw_centered(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float, rain: float = 0., jam: float = 0.) -> None:
    # white, blended toward RAIN_BLUE by rain and JAM_ORANGE by jam
    r, g, b = (round(255 + (cr - 255) * rain + (cj - 255) * jam) for cr, cj in zip(RAIN_BLUE, JAM_ORANGE, strict=True))
    pos = rl.Vector2(rect.x + (rect.width - texture.width) / 2, rect.y + y - texture.height / 2)
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, rl.Color(r, g, b, round(255 * alpha)))
