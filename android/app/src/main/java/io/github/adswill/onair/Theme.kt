// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair

import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Shapes
import androidx.compose.material3.Typography
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.CompositionLocalProvider
import androidx.compose.runtime.Immutable
import androidx.compose.runtime.remember
import androidx.compose.runtime.staticCompositionLocalOf
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.font.Font
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp

/*
 * The OnAir look on Android: the same one scheme as the desktop (app/ui/theme.h): flat neutral greys, square corners, 1 dp rules, one
 * blue accent, amber and red only for real warnings. Inter for words, JetBrains Mono for numbers. android/docs/STYLE.md lists the rules.
 */

@Immutable
class Palette(
    /** Behind everything. */
    val window: Color,
    /** Under the spectrum and waterfall. */
    val plate: Color,
    /** Bars, the tab bar, data panels. */
    val panel: Color,
    /** The 30 dp bar over a group. */
    val header: Color,
    /** 1 dp rules between areas. */
    val border: Color,
    /** The fainter rule between two rows. */
    val rule: Color,
    /** Text fields, drop-downs, the log. */
    val field: Color,
    /** A button's face and the line around it. */
    val button: Color, val edge: Color,
    val text: Color,
    /** Labels, units, captions. */
    val muted: Color,
    /** The leading zeros of the frequency. */
    val zero: Color,
    val accent: Color,
    /** Only where they mean a status. */
    val ok: Color, val warn: Color, val bad: Color,
    /** The spectrum line. */
    val trace: Color,
    val grid: Color,
    /** The user's own position on a map. */
    val bright: Color,
    /** Labels on the plot. */
    val plotText: Color,
    /** The chosen row or tab. */
    val selected: Color,
    /** The record button while it records. */
    val recording: Color,
)

val OnAirPalette = Palette(
    window = Color(0xFF141414), plate = Color(0xFF101010), panel = Color(0xFF1C1C1C), header = Color(0xFF282828), border = Color(0xFF333333),
    rule = Color(0xFF242424), field = Color(0xFF1C1C1C), button = Color(0xFF2B2B2B), edge = Color(0xFF3B3B3B), text = Color(0xFFD6D6D6),
    muted = Color(0xFFA0A0A0), zero = Color(0xFF858585), accent = Color(0xFF4F97D4), ok = Color(0xFF5AA469), warn = Color(0xFFD9A441),
    bad = Color(0xFFE0564C), trace = Color(0xFFD6D6D6), grid = Color(0xFF262626), bright = Color.White, plotText = Color(0xFFA0A0A0),
    selected = Color(0xFF23496B), recording = Color(0xFF4A2320),
)

/** The accessibility setting "High contrast": black, white text and rules, brighter signal colours. */
val HighContrastPalette = Palette(
    window = Color.Black, plate = Color.Black, panel = Color.Black, header = Color(0xFF202020), border = Color.White, rule = Color(0xFF6E6E6E),
    field = Color.Black, button = Color(0xFF202020), edge = Color.White, text = Color.White, muted = Color(0xFFE0E0E0), zero = Color(0xFFB0B0B0),
    accent = Color(0xFF8FE3FF), ok = Color(0xFF7CFF9E), warn = Color(0xFFFFD84D), bad = Color(0xFFFF8A80), trace = Color.White, grid = Color(0xFF5A5A5A),
    bright = Color.White, plotText = Color.White, selected = Color(0xFF005A75), recording = Color(0xFF5A1010),
)

/** WCAG contrast ratio of two opaque colours (1 to 21). */
fun contrastRatio(a: Color, b: Color): Double {
    fun lum(c: Color): Double {
        fun ch(v: Float): Double { val d = v.toDouble(); return if (d <= 0.03928) d / 12.92 else Math.pow((d + 0.055) / 1.055, 2.4) }
        return 0.2126 * ch(c.red) + 0.7152 * ch(c.green) + 0.0722 * ch(c.blue)
    }
    val x = lum(a); val y = lum(b)
    return (maxOf(x, y) + 0.05) / (minOf(x, y) + 0.05)
}

val LocalPalette = staticCompositionLocalOf { OnAirPalette }

/** JetBrains Mono (OFL 1.1, third_party/fonts): numbers, decoded text, the frequency. */
val Mono = FontFamily(
    Font(R.font.jetbrains_mono_regular, FontWeight.Normal),
    Font(R.font.jetbrains_mono_bold, FontWeight.Bold),
)

/** Inter (OFL 1.1, third_party/fonts): all other interface text. */
val Sans = FontFamily(
    Font(R.font.inter_regular, FontWeight.Normal),
    Font(R.font.inter_medium, FontWeight.Medium),
    Font(R.font.inter_semibold, FontWeight.SemiBold),
)

/** Text sizes in sp. */
object TypeScale {
    const val CAPTION = 12
    const val SMALL = 13
    const val BODY = 14
    const val BODY_LARGE = 15
    const val TITLE = 16
    const val DISPLAY = 20
    const val HERO = 32
}

/** Spacing in dp, and the touch minimum. */
@Immutable
data class Spacing(
    val xxs: Dp = 2.dp, val xs: Dp = 3.dp, val s: Dp = 4.dp, val m: Dp = 6.dp, val l: Dp = 8.dp, val xl: Dp = 12.dp, val xxl: Dp = 16.dp,
    /** Material's minimum touch target; every tappable thing is at least this big. */
    val touch: Dp = 48.dp,
)

val LocalSpacing = staticCompositionLocalOf { Spacing() }

/** True when animations should be skipped: the system's "remove animations" or the app's own setting. */
val LocalReducedMotion = staticCompositionLocalOf { false }

/** Square everywhere; buttons and fields lose a hair of their corner so the 1 dp line does not look sharp. */
val ControlShape = RoundedCornerShape(2.dp)
private val OnAirShapes = Shapes(extraSmall = ControlShape, small = ControlShape, medium = ControlShape, large = ControlShape, extraLarge = ControlShape)

private fun scheme(p: Palette) = darkColorScheme().copy(
    primary = p.accent, onPrimary = p.plate, primaryContainer = p.selected, onPrimaryContainer = p.text,
    secondary = p.accent, onSecondary = p.plate, secondaryContainer = p.button, onSecondaryContainer = p.text,
    tertiary = p.ok, onTertiary = p.plate,
    background = p.window, onBackground = p.text, surface = p.window, onSurface = p.text,
    surfaceVariant = p.panel, onSurfaceVariant = p.muted, surfaceContainerLowest = p.field, surfaceContainerLow = p.panel,
    surfaceContainer = p.panel, surfaceContainerHigh = p.panel, surfaceContainerHighest = p.button,
    inverseSurface = p.text, inverseOnSurface = p.window, surfaceTint = Color.Transparent,
    outline = p.border, outlineVariant = p.border, error = p.bad, onError = p.plate, scrim = Color(0x99000000),
)

private fun typography(p: Palette): Typography {
    fun s(size: Int, family: FontFamily = Sans, weight: FontWeight = FontWeight.Normal, color: Color = p.text) =
        TextStyle(fontFamily = family, fontSize = size.sp, fontWeight = weight, color = color, lineHeight = (size * 1.3f).sp)
    val semi = FontWeight.SemiBold
    return Typography(
        displayLarge = s(TypeScale.HERO, Mono), displayMedium = s(TypeScale.HERO, Mono), displaySmall = s(TypeScale.HERO, Mono),
        headlineLarge = s(TypeScale.DISPLAY, weight = semi), headlineMedium = s(TypeScale.DISPLAY, weight = semi), headlineSmall = s(TypeScale.TITLE, weight = semi),
        titleLarge = s(TypeScale.TITLE, weight = semi), titleMedium = s(TypeScale.TITLE, weight = semi), titleSmall = s(TypeScale.BODY, weight = semi),
        bodyLarge = s(TypeScale.BODY), bodyMedium = s(TypeScale.BODY), bodySmall = s(TypeScale.SMALL, color = p.muted),
        labelLarge = s(TypeScale.BODY, weight = FontWeight.Medium), labelMedium = s(TypeScale.SMALL, weight = FontWeight.Medium), labelSmall = s(TypeScale.CAPTION, color = p.muted),
    )
}

/** The theme. [reducedMotion] turns animations off everywhere that reads [LocalReducedMotion]. */
@Composable
fun OnAirTheme(reducedMotion: Boolean = false, highContrast: Boolean = false, content: @Composable () -> Unit) {
    val p = if (highContrast) HighContrastPalette else OnAirPalette
    val type = remember(p) { typography(p) }
    val colors = remember(p) { scheme(p) }
    CompositionLocalProvider(LocalPalette provides p, LocalReducedMotion provides reducedMotion) {
        MaterialTheme(colorScheme = colors, typography = type, shapes = OnAirShapes, content = content)
    }
}
