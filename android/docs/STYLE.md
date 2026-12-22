# OnAir SDR for Android: style

The phone app has the same look as the desktop program: one flat grey scheme, square corners, thin rules, dense rows. The tokens are in
`app/src/main/java/io/github/adswill/onair/Theme.kt`; the desktop's are in `app/ui/theme.h`.

## Colours (`LocalPalette.current`)

| Token | Value | Use |
| --- | --- | --- |
| `window` | `#141414` | behind everything |
| `plate` | `#101010` | under the spectrum and waterfall |
| `panel` | `#1C1C1C` | bars at the top and bottom, the tab bar |
| `header` | `#282828` | the bar over a group (`HeaderBar`), table heads |
| `border` / `rule` | `#333333` / `#242424` | 1 dp rule between areas / between two rows |
| `field`, `button`, `edge` | `#1C1C1C`, `#2B2B2B`, `#3B3B3B` | drop-downs and text fields, button faces, the line around them |
| `text`, `muted`, `zero` | `#D6D6D6`, `#A0A0A0`, `#858585` | text, labels, leading zeros and disabled text |
| `accent` | `#4F97D4` | the dial, the line over the chosen tab, a ticked box |
| `selected` | `#23496B` | the chosen row, tab or chip |
| `ok`, `warn`, `bad` | `#5AA469`, `#D9A441`, `#E0564C` | only where they mean a status |
| `recording` | `#4A2320` | the record button while it records |
| `trace`, `grid`, `plotText` | `#D6D6D6`, `#262626`, `#A0A0A0` | the plot |

There is one scheme. The accessibility setting "High contrast" swaps it for `HighContrastPalette` (black, white, brighter signal
colours). `AccessibilityTest` checks the contrast of both. The waterfall colour maps in `Colormaps.kt` are the twin of
`app/gfx/colormap.h`: a change there is a change here.

## Type

`Sans` (Inter) for words, `Mono` (JetBrains Mono) for numbers, decoded text and the frequency. Both are the repository's own files
(`third_party/fonts`, SIL OFL 1.1), copied to `res/font/`. Sizes in `sp`, from `TypeScale`: 12, 13, 14, 15, 16, 20, 32.

## Widgets (`Widgets.kt`)

`HeaderBar` over a `Section` of rows: `CheckRow` (box on the right), `Dropdown` with a label (list on the right), `SliderRow`,
`LinkRow`, `ValueRow`. `KeyValue` for decoded facts, `PanelButton`, `OnAirIconButton`, `Chip` (small choices), `TextBox`. Use them instead
of raw Material components. Icons are in `OnAirIcons`.

## Rules for screens and mode panels

1. One control has one place. Before adding a setting, look whether a screen has it already.
2. Amber and red are for warnings. No decorative colour, no card around a single value, no outline around a selection.
3. 48 dp targets; `contentDescription` on every icon-only control; `heading()` on section titles; `stateDescription` on toggles and
   sliders.
4. No fixed heights around text (text goes to 200 %); long rows scroll or wrap; the frequency shrinks to fit instead.
5. Animations only through `LocalReducedMotion` (snap when it is true).
6. Performance: read fast-changing values (spectrum frames) in the draw phase, use `derivedStateOf` for values computed from fast
   flows, never allocate per frame in a draw.
7. Strings in `res/values/strings.xml` and `res/values-zh/strings.xml`: plain, short, sentence case.
