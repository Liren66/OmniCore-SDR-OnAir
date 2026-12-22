// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair

import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.SolidColor
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.StrokeJoin
import androidx.compose.ui.graphics.vector.ImageVector
import androidx.compose.ui.graphics.vector.addPathNodes
import androidx.compose.ui.unit.dp

/**
 * OnAir's own line icons: 24-unit grid, 1.8-unit strokes with round caps, the thin-rule look of the desktop's icon set
 * (app/ui/icons.h). Drawn black and tinted by Icon(), so they follow the palette. No icon font, nothing downloaded.
 */
object OnAirIcons {
    private fun icon(name: String, vararg strokes: String, fills: List<String> = emptyList()): ImageVector {
        val b = ImageVector.Builder(name, 24.dp, 24.dp, 24f, 24f)
        for (d in strokes) b.addPath(
            addPathNodes(d), stroke = SolidColor(Color.Black), strokeLineWidth = 1.8f, strokeLineCap = StrokeCap.Round,
            strokeLineJoin = StrokeJoin.Round,
        )
        for (d in fills) b.addPath(addPathNodes(d), fill = SolidColor(Color.Black))
        return b.build()
    }

    /** The OnAir glyph (the launcher icon): a dot with two pairs of arcs. */
    val Glyph = icon(
        "onair",
        "M7.2 7.6A6.6 6.6 0 0 0 7.2 16.4", "M16.8 7.6A6.6 6.6 0 0 1 16.8 16.4",
        "M4.4 4.8A10.6 10.6 0 0 0 4.4 19.2", "M19.6 4.8A10.6 10.6 0 0 1 19.6 19.2",
        fills = listOf("M12 12m-2.2 0a2.2 2.2 0 1 1 4.4 0a2.2 2.2 0 1 1 -4.4 0"),
    )
    val Stop = icon("stop", fills = listOf("M6.5 6.5H17.5V17.5H6.5Z"))
    val Record = icon("record", fills = listOf("M12 12m-6 0a6 6 0 1 1 12 0a6 6 0 1 1 -12 0"))
    val Plus = icon("plus", "M12 5V19", "M5 12H19")
    val Minus = icon("minus", "M5 12H19")
    val ChevronDown = icon("chevron_down", "M6 9L12 15L18 9")
    val ChevronRight = icon("chevron_right", "M9 6L15 12L9 18")
    val Back = icon("back", "M15 5L8 12L15 19")
    val Close = icon("close", "M6 6L18 18", "M18 6L6 18")
    val Check = icon("check", "M5 12.5L10 17.5L19 7")
    val Search = icon("search", "M10.5 10.5m-6 0a6 6 0 1 0 12 0a6 6 0 1 0 -12 0", "M15 15L20 20")
    val Speaker = icon("speaker", "M4 9.5H8L13 5.5V18.5L8 14.5H4Z", "M16 9A4 4 0 0 1 16 15", "M18.5 6.5A7.5 7.5 0 0 1 18.5 17.5")
    val SpeakerOff = icon("speaker_off", "M4 9.5H8L13 5.5V18.5L8 14.5H4Z", "M16 9.5L21 14.5", "M21 9.5L16 14.5")
    val Sliders = icon("sliders", "M4 7H13", "M17 7H20", "M15 5V9", "M4 12H7", "M11 12H20", "M9 10V14", "M4 17H14", "M18 17H20", "M16 15V19")
    val Share = icon("share", "M12 15V4", "M8 8L12 4L16 8", "M5 13V20H19V13")
    val Network = icon("network", "M3.5 9A12 12 0 0 1 20.5 9", "M6.5 12.5A7.5 7.5 0 0 1 17.5 12.5", "M9.5 16A3 3 0 0 1 14.5 16", "M12 19.5V19.6")
    val Usb = icon("usb", "M12 3V18", "M9 6L12 3L15 6", "M12 13L7.5 10.5V8.5", "M12 15.5L16.5 13V11", "M12 20m-1.6 0a1.6 1.6 0 1 0 3.2 0a1.6 1.6 0 1 0 -3.2 0")
    val File = icon("file", "M6 3H14L18 7V21H6Z", "M14 3V7H18")
    val Wave = icon("wave", "M2 12C4 6 6 6 8 12S12 18 14 12S18 6 22 12")
}
