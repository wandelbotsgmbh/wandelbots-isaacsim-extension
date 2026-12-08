import omni.ui as ui
from typing import Any, Callable, Optional
from wandelbots.omni.ui.colors import NOVAColor
from wandelbots.omni.ui.wb_theme import (
    CORNER_RADIUS,
    INDENT_STEP,
    SPACING_MD,
)
from wandelbots.omni.ui.utils import get_icon, is_ui_busy

_HEADER_HEIGHT = 30
# Top/bottom inset so the header content (label, leading widget, icon buttons)
# never touches the card's rounded borders. The target visual margin is 8px to
# the *pure text*, but a font-14 label box is ~3px taller than its glyphs
# (line-height padding), so an 8px spacer to the box would read as ~11px to the
# text. 5px to the box therefore lands the visible text at ~8px, while still
# clearing the 20px icon buttons (5 + 20 + 5 = 30). The content row itself is
# height-0 (content-driven) so a word-wrapped multi-line title grows the header.
_HEADER_VERTICAL_PADDING = 5

# Triangle geometry as (alignment, width, height) for each collapsed state.
_TRIANGLE_COLLAPSED = (ui.Alignment.RIGHT_CENTER, 6, 9)
_TRIANGLE_EXPANDED = (ui.Alignment.CENTER_BOTTOM, 9, 6)


class CollapsibleSection(ui.VStack):
    """Collapsible section whose header can host interactive widgets.

    Only the triangle + label area toggles the section.  Widgets added
    via *build_header_fn* sit outside the toggle area so they receive
    their own mouse events without side-effects.
    """

    # omni.ui reports a Rectangle as ``hovered`` for the WHOLE of its bounds, so
    # while the cursor is over a nested child header, every ancestor header also
    # reports hovered. We therefore can't trust a single "active" pointer: we
    # keep the full set of sections currently reporting a raw hover and, on every
    # change, recompute which single header should be lit (the innermost one).
    # Recomputing from live state means a highlight can never get stranded by
    # out-of-order or dropped enter/leave events.
    _raw_hovered: set["CollapsibleSection"] = set()
    # The one section whose header is lit right now (at most one at a time).
    _highlighted: Optional["CollapsibleSection"] = None

    def __init__(
        self,
        title: str,
        collapsed: bool = True,
        build_header_fn: Optional[Callable[["CollapsibleSection"], None]] = None,
        build_leading_fn: Optional[Callable[["CollapsibleSection"], None]] = None,
        on_collapsed_changed: Optional[Callable[[bool], None]] = None,
        header_color: NOVAColor = NOVAColor.SURFACE_OVERLAY,
        header_hover_color: NOVAColor = NOVAColor.SURFACE_OVERLAY_HOVER,
        title_color: Optional[NOVAColor] = None,
        title_icon: Optional[str] = None,
        subtitle: Optional[str] = None,
        margin: int = 1,
        content_padding: int = 1,
        card_padding: Optional[int] = None,
        arrow_size: int = 16,
        **kwargs: Any,
    ):
        """*card_padding* switches to the card look: that padding around the
        header and the body and between them, the arrow in an *arrow_size*
        square, the *subtitle* on the right of the header. *margin* and
        *content_padding* still apply only to the default look."""
        kwargs.setdefault("height", 0)
        super().__init__(**kwargs)

        self._title = title
        self._subtitle = subtitle
        self._collapsed = collapsed
        self._body: Optional[ui.VStack] = None
        self._body_container: Optional[ui.VStack] = None
        self._section_bg: Optional[ui.Rectangle] = None
        self._header_bg: Optional[ui.Rectangle] = None
        self._build_header_fn = build_header_fn
        self._build_leading_fn = build_leading_fn
        self._on_collapsed_changed = on_collapsed_changed
        self._header_color = header_color
        self._header_hover_color = header_hover_color
        self._title_color = title_color
        self._title_icon = title_icon
        self._content_padding = content_padding
        self._triangle: Optional[ui.Triangle] = None
        self._title_label: Optional[ui.Label] = None
        self._subtitle_label: Optional[ui.Label] = None
        self._card_padding = card_padding
        self._arrow_size = arrow_size
        if card_padding is None:
            self._triangle_shapes = (_TRIANGLE_COLLAPSED, _TRIANGLE_EXPANDED)
        else:
            # The design's arrow fills half its slot one way, a quarter the other.
            long_side, short_side = arrow_size // 2, arrow_size // 4
            self._triangle_shapes = (
                (ui.Alignment.RIGHT_CENTER, short_side, long_side),
                (ui.Alignment.CENTER_BOTTOM, long_side, short_side),
            )

        # Outer gap between this card and its siblings / parent edges.
        # NOTE: applied via Spacers in ``_build`` (see below), NOT via
        # ``self.set_style({"margin": ...})``. An unselectored margin style on
        # this VStack cascades into EVERY descendant (including a nested switch's
        # track/toggle rectangles) and mis-positions them.
        self._margin = margin

        if card_padding is None:
            self._build(collapsed)
        else:
            self._build_card(collapsed)

    @property
    def collapsed(self) -> bool:
        return self._collapsed

    @collapsed.setter
    def collapsed(self, value: bool) -> None:
        if self._collapsed == value:
            return
        self._collapsed = value
        self._update_triangle()
        if self._body_container:
            self._body_container.visible = not value
        if self._on_collapsed_changed:
            self._on_collapsed_changed(value)

    @property
    def body(self) -> ui.VStack:
        return self._body

    def set_header_mouse_pressed_fn(self, fn: Callable) -> None:
        """Attach an extra mouse-pressed handler to the header background.

        Useful for e.g. right-click context menus on the header. Does not
        interfere with the left-click toggle on the triangle/label.
        """
        if self._header_bg:
            self._header_bg.set_mouse_pressed_fn(fn)

    @property
    def title(self) -> str:
        return self._title

    @title.setter
    def title(self, value: str) -> None:
        self._title = value
        if self._title_label:
            self._title_label.text = value

    @property
    def subtitle(self) -> Optional[str]:
        return self._subtitle

    @subtitle.setter
    def subtitle(self, value: str) -> None:
        self._subtitle = value
        if self._subtitle_label:
            self._subtitle_label.text = value

    def _build(self, collapsed: bool) -> None:
        # The outer gap is made of Spacers, not a margin style, see __init__.
        margin = self._margin
        with self:
            if margin:
                ui.Spacer(height=margin)
            with ui.HStack(spacing=0):
                if margin:
                    ui.Spacer(width=margin)
                self._build_surface(
                    collapsed, self._build_header_row, self._build_body_slot
                )
                if margin:
                    ui.Spacer(width=margin)
            if margin:
                ui.Spacer(height=margin)

    def _build_card(self, collapsed: bool) -> None:
        """One padding around the header and the body, the same gap between them,
        the arrow in a square slot and the title in the secondary text colour, as
        the NOVA design system draws a section."""
        with self:
            self._build_surface(
                collapsed, self._build_card_header_row, self._build_card_body_slot
            )

    def _build_surface(
        self,
        collapsed: bool,
        build_header_row: Callable[[bool], None],
        build_body_slot: Callable[[], None],
    ) -> None:
        """The surface both looks share: a background over the whole section, a
        header on top of it and the collapsible body below the header."""
        with ui.ZStack():
            self._section_bg = ui.Rectangle(
                style={
                    "background_color": self._header_color.color,
                    "border_radius": CORNER_RADIUS,
                },
            )
            with ui.VStack(spacing=0):
                # The hover overlay hugs the header, so hovering the body never
                # lights it up.
                with ui.ZStack(height=0):
                    self._build_header_background()
                    with ui.VStack(height=0):
                        build_header_row(collapsed)
                self._body_container = ui.VStack(visible=not collapsed, spacing=0)
                with self._body_container:
                    build_body_slot()

    def _build_header_background(self) -> None:
        # Transparent until hovered, so the section background shows through.
        self._header_bg = ui.Rectangle(
            style={
                "background_color": NOVAColor.SURFACE_TRANSPARENT.color,
                "border_radius": CORNER_RADIUS,
            },
        )
        # Bound methods, not weak_cb: most callers drop the section after
        # building it, and a weak reference would then silently drop every
        # click and hover on a header omni.ui still draws.
        self._header_bg.set_mouse_hovered_fn(self._on_header_hover)

    def _build_header_row(self, collapsed: bool) -> None:
        # The row is inset vertically so the label and the header icon buttons
        # keep a margin from the card's borders. It is height 0, so a long,
        # word-wrapped title grows the header; the 20px icon buttons keep the
        # floor at the original 30px for a single-line title.
        ui.Spacer(height=_HEADER_VERTICAL_PADDING)
        with ui.HStack(height=0, spacing=0):
            ui.Spacer(width=10)
            self._build_arrow_slot(collapsed)
            ui.Spacer(width=6)
            self._build_leading_widgets()
            self._build_title_and_subtitle()
            if self._title_icon:
                self._build_title_icon()
            self._build_trailing_widgets(spacing=2)
            ui.Spacer(width=6)
        ui.Spacer(height=_HEADER_VERTICAL_PADDING)

    def _build_arrow_slot(self, collapsed: bool) -> None:
        with ui.VStack(width=10):
            ui.Spacer()
            self._triangle = self._make_triangle(collapsed)
            self._triangle.set_mouse_pressed_fn(self._on_toggle_pressed)
            ui.Spacer()

    def _build_leading_widgets(self) -> None:
        if not self._build_leading_fn:
            return
        with ui.HStack(width=0, spacing=6):
            self._build_leading_fn(self)
        ui.Spacer(width=6)

    def _build_trailing_widgets(self, spacing: int) -> None:
        if not self._build_header_fn:
            return
        with ui.HStack(width=0, spacing=spacing):
            self._build_header_fn(self)

    def _build_title_and_subtitle(self) -> None:
        # With a subtitle or an icon the title hugs its text and the subtitle
        # takes the remaining width, so a long subtitle wraps instead of
        # squeezing the title.
        title_hugs_text = bool(self._title_icon or self._subtitle)
        on_pressed = self._on_toggle_pressed
        self._title_label = ui.Label(
            self._title,
            width=0 if title_hugs_text else ui.Fraction(1),
            word_wrap=not title_hugs_text,
            style_type_name_override="CollapsableFrame.Header",
            style=self._title_tint(),
            mouse_pressed_fn=on_pressed,
        )
        if not self._subtitle:
            return
        ui.Spacer(width=8)
        self._subtitle_label = ui.Label(
            self._subtitle,
            width=ui.Fraction(1),
            word_wrap=True,
            style={"color": NOVAColor.TEXT_SECONDARY.color},
            mouse_pressed_fn=on_pressed,
        )

    def _build_title_icon(self) -> None:
        if self._title_icon is None:
            return
        ui.Spacer(width=6)
        with ui.VStack(width=16):
            ui.Spacer()
            ui.Image(
                get_icon(self._title_icon),
                width=16,
                height=16,
                style=self._title_tint(),
            )
            ui.Spacer()
        ui.Spacer()

    def _title_tint(self) -> dict:
        return {"color": self._title_color.color} if self._title_color else {}

    def _build_body_slot(self) -> None:
        # The body is indented one INDENT_STEP past the header so a nested
        # section's card sits inset from its parent and the depth reads visually.
        # The inset is the same on both sides, so the body keeps a margin to the
        # card's right border too.
        self._build_inset_body(
            side_inset=self._content_padding + INDENT_STEP,
            vertical_gap=self._content_padding,
            gap_above=True,
        )

    def _build_inset_body(
        self, side_inset: int, vertical_gap: int, gap_above: bool
    ) -> None:
        # Explicit Spacers rather than a margin style: an unselected margin
        # cascades into every descendant, nested switch rectangles included,
        # and mis-positions them.
        if vertical_gap and gap_above:
            ui.Spacer(height=vertical_gap)
        with ui.HStack(spacing=0):
            ui.Spacer(width=side_inset)
            self._body = ui.VStack(spacing=0)
            ui.Spacer(width=side_inset)
        if vertical_gap:
            ui.Spacer(height=vertical_gap)

    def _build_card_header_row(self, collapsed: bool) -> None:
        card_padding = self._card_padding or 0
        ui.Spacer(height=card_padding)
        with ui.HStack(height=0, spacing=0):
            ui.Spacer(width=card_padding)
            self._build_card_header(collapsed)
            ui.Spacer(width=card_padding)
        ui.Spacer(height=card_padding)

    def _build_card_body_slot(self) -> None:
        card_padding = self._card_padding or 0
        self._build_inset_body(
            side_inset=card_padding, vertical_gap=card_padding, gap_above=False
        )

    def _build_card_header(self, collapsed: bool) -> None:
        on_pressed = self._on_toggle_pressed
        with ui.ZStack(width=self._arrow_size, height=self._arrow_size):
            # The whole slot toggles, not only the few pixels of the triangle.
            ui.Rectangle(
                style={"background_color": NOVAColor.SURFACE_TRANSPARENT.color},
                mouse_pressed_fn=on_pressed,
            )
            with ui.VStack():
                ui.Spacer()
                with ui.HStack(height=0):
                    ui.Spacer()
                    self._triangle = self._make_triangle(collapsed)
                    self._triangle.set_mouse_pressed_fn(on_pressed)
                    ui.Spacer()
                ui.Spacer()
        ui.Spacer(width=SPACING_MD)
        self._build_leading_widgets()
        self._title_label = ui.Label(
            self._title,
            width=ui.Fraction(1),
            alignment=ui.Alignment.LEFT_CENTER,
            style={"color": (self._title_color or NOVAColor.TEXT_SECONDARY).color},
            mouse_pressed_fn=on_pressed,
        )
        if self._subtitle is not None:
            ui.Spacer(width=SPACING_MD)
            self._subtitle_label = ui.Label(
                self._subtitle,
                width=0,
                alignment=ui.Alignment.RIGHT_CENTER,
                style={"color": NOVAColor.TEXT_DISABLED.color},
                mouse_pressed_fn=on_pressed,
            )
        if self._build_header_fn:
            ui.Spacer(width=SPACING_MD)
            self._build_trailing_widgets(spacing=SPACING_MD)

    def _on_toggle_pressed(
        self, _x: float, _y: float, button: int, _modifiers: int
    ) -> None:
        if button == 0:
            self._toggle()

    def _toggle(self):
        # Ignore header toggles while a blocking operation runs. The toggle is
        # driven by a custom mouse handler, which omni.ui's ``enabled`` does not
        # gate, so consult the global busy gate here.
        if is_ui_busy():
            return
        self.collapsed = not self._collapsed

    def _on_header_hover(self, hovered: bool) -> None:
        if not self._header_bg:
            return
        cls = CollapsibleSection
        if hovered:
            cls._raw_hovered.add(self)
        else:
            cls._raw_hovered.discard(self)
        cls._refresh_highlight()

    @classmethod
    def clear_hover_state(cls):
        """Forget all tracked hovers and clear the current highlight.

        A modal dialog (e.g. a file picker) opened from a header button steals
        input, so the header's ``hovered=False`` leave event is never delivered
        and the section would otherwise stay stranded in ``_raw_hovered`` and
        keep (or steal) the highlight. Callers opening such a modal should reset
        the tracking; the next pointer move re-establishes the correct hover.
        """
        cls._raw_hovered.clear()
        if cls._highlighted is not None:
            cls._highlighted._set_header_highlight(False)
            cls._highlighted = None

    @classmethod
    def _refresh_highlight(cls):
        # Among all sections currently reporting a raw hover, the one the cursor
        # is really over is the innermost = the narrowest header (nested cards
        # are inset per level, so a child header is always strictly narrower than
        # its ancestors'; unrelated siblings never overlap, so at most one chain
        # is hovered at a time). Recomputing the winner from scratch guarantees
        # exactly one lit header that always matches the live pointer position.
        winner: Optional["CollapsibleSection"] = None
        best_width: Optional[float] = None
        for section in list(cls._raw_hovered):
            bg = section._header_bg
            width = bg.computed_width if bg is not None else 0
            if width <= 0:
                # A detached/rebuilt section that never reported its leave; drop
                # it so a stale entry can't suppress or steal the highlight.
                cls._raw_hovered.discard(section)
                continue
            if best_width is None or width < best_width:
                best_width = width
                winner = section
        if winner is cls._highlighted:
            return
        if cls._highlighted is not None:
            cls._highlighted._set_header_highlight(False)
        cls._highlighted = winner
        if winner is not None:
            winner._set_header_highlight(True)

    def _set_header_highlight(self, highlighted: bool) -> None:
        if not self._header_bg:
            return
        # The header overlay sits on top of the full-section background, so its
        # non-hover state is transparent (background shows through) and it only
        # paints the hover color while highlighted.
        color = (
            self._header_hover_color.color
            if highlighted
            else NOVAColor.SURFACE_TRANSPARENT.color
        )
        try:
            self._header_bg.style = {
                "background_color": color,
                "border_radius": CORNER_RADIUS,
            }
        except Exception:
            # The underlying rectangle was destroyed (section rebuilt) before its
            # highlight could be reset; nothing to paint.
            pass

    def _make_triangle(self, collapsed: bool) -> ui.Triangle:
        alignment, width, height = self._triangle_shapes[0 if collapsed else 1]
        return ui.Triangle(
            width=width,
            height=height,
            alignment=alignment,
            name="collapsible_triangle",
            style={
                "background_color": NOVAColor.COLLAPSIBLE_SECTION_HEADER_ICON.color,
                "color": NOVAColor.COLLAPSIBLE_SECTION_HEADER_ICON.color,
            },
        )

    def _update_triangle(self):
        if not self._triangle:
            return
        alignment, width, height = self._triangle_shapes[0 if self._collapsed else 1]
        self._triangle.alignment = alignment
        self._triangle.width = ui.Length(width)
        self._triangle.height = ui.Length(height)
