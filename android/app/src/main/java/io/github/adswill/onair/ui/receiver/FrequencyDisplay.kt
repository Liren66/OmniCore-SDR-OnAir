// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.receiver

import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.AnnotatedString
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import io.github.adswill.onair.CheckRow
import io.github.adswill.onair.Dropdown
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.LocalSpacing
import io.github.adswill.onair.Mono
import io.github.adswill.onair.OnAirIconButton
import io.github.adswill.onair.OnAirIcons
import io.github.adswill.onair.R
import io.github.adswill.onair.TextBox
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.ui.nav.DeepLink
import java.util.Locale
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.roundToLong

/** The steps of the − and + buttons (Hz); 0 = automatic, from the mode's channel. */
val StepChoices = doubleArrayOf(0.0, 1.0, 10.0, 100.0, 1e3, 5e3, 9e3, 10e3, 12.5e3, 25e3, 100e3, 1e6)

/** The automatic step for a channel [channelHz] wide: about half a channel, from the usual raster. */
fun autoStepHz(channelHz: Double): Double {
    if (channelHz <= 0) return 1e3
    val target = channelHz / 2
    return StepChoices.filter { it > 0 && it <= target }.maxOrNull() ?: 1.0
}

/** [hz] moved to the nearest whole multiple of [stepHz] (a tap on the spectrum with "Tap tunes in steps", #993); [stepHz] 0 leaves it free. */
fun snapToStep(hz: Double, stepHz: Double): Double = if (stepHz > 0 && hz.isFinite()) Math.round(hz / stepHz) * stepHz else hz

/**
 * Where the − ([dir] -1) and + ([dir] 1) buttons go from [hz]. [aligned] ("Tap tunes in steps", #1023): the next whole multiple of [stepHz], so a
 * dial left between two steps by a drag comes back onto them; otherwise one step from where the dial is (PMR446 and other channel plans that do
 * not start at a multiple of their step need that).
 */
fun stepFrom(hz: Double, stepHz: Double, dir: Int, aligned: Boolean): Double {
    if (!aligned || stepHz <= 0 || !hz.isFinite()) return hz + dir * stepHz
    val n = hz / stepHz
    val near = Math.round(n).toDouble()
    val from = if (abs(n - near) * stepHz < 0.5) near else if (dir > 0) floor(n) else ceil(n)   // half a hertz off counts as on the step
    return (from + dir) * stepHz
}

fun stepText(hz: Double): String = when {
    hz >= 1e6 -> String.format(Locale.US, "%.0f MHz", hz / 1e6)
    hz >= 1e3 -> String.format(Locale.US, "%.1f kHz", hz / 1e3).replace(".0 ", " ")
    else -> String.format(Locale.US, "%.0f Hz", hz)
}

/** The readout as the desktop draws it: at least nine digits in groups of three, the leading zeros dimmed. */
fun freqDigits(mhz: Double, dim: Color, lit: Color): AnnotatedString {
    val hz = (mhz * 1e6).roundToLong().coerceAtLeast(0)
    val digits = String.format(Locale.US, "%09d", hz).let { it.padStart((it.length + 2) / 3 * 3, '0') }
    val last = digits.length - 7                                                        // the MHz units digit and below stay lit
    val firstLit = digits.indexOfFirst { it != '0' }.let { if (it < 0) last else minOf(it, last) }
    return buildAnnotatedString {
        digits.forEachIndexed { i, c ->
            if (i > 0 && i % 3 == 0) withStyle(SpanStyle(color = if (i <= firstLit) dim else lit)) { append('.') }
            withStyle(SpanStyle(color = if (i < firstLit) dim else lit)) { append(c) }
        }
    }
}

/** Speakable frequency: "100.5 megahertz" style for TalkBack. */
fun freqSpoken(mhz: Double): String = String.format(Locale.US, "%.6f", mhz).trimEnd('0').trimEnd('.') + " MHz"

/**
 * The frequency: tap the digits to type one (100.5, 100.5M, 7074k, 1.09G) or to change the step, − / + move by the step. The digits
 * shrink to fit the width (also at 200 % text size) instead of wrapping.
 */
@Composable
fun FrequencyDisplay(
    freqMhz: Double, stepHz: Double, autoStep: Double, onTune: (Double) -> Unit, onStepHz: (Double) -> Unit,
    modifier: Modifier = Modifier, maxSize: Int = TypeScale.HERO, aligned: Boolean = false, onAligned: (Boolean) -> Unit = {},
) {
    val p = LocalPalette.current
    var editing by remember { mutableStateOf(false) }
    val step = if (stepHz > 0) stepHz else autoStep
    val editDesc = stringResource(R.string.cd_edit_frequency, freqSpoken(freqMhz))
    val digits = freqDigits(freqMhz, p.zero, p.text)
    Row(modifier, verticalAlignment = Alignment.CenterVertically) {
        BoxWithConstraints(Modifier.weight(1f), contentAlignment = Alignment.CenterStart) {
            // a monospace character is 0.6 em wide; three more for the small "Hz"
            val fitPx = constraints.maxWidth / ((digits.length + 2) * 0.61f)
            val size = with(LocalDensity.current) { minOf(maxSize.sp.toPx(), fitPx).toSp() }
            Row(
                Modifier.heightIn(min = LocalSpacing.current.touch).clickable(role = Role.Button, onClickLabel = editDesc) { editing = true }
                    .semantics(mergeDescendants = true) { contentDescription = editDesc },
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(digits, fontFamily = Mono, fontSize = size, maxLines = 1, softWrap = false)
                Text(stringResource(R.string.hz), Modifier.padding(start = 6.dp), color = p.muted, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp, maxLines = 1, softWrap = false)
            }
        }
        OnAirIconButton(OnAirIcons.Minus, stringResource(R.string.cd_step_down, stepText(step)), framed = false) { onTune(stepFrom(freqMhz * 1e6, step, -1, aligned) / 1e6) }
        OnAirIconButton(OnAirIcons.Plus, stringResource(R.string.cd_step_up, stepText(step)), framed = false) { onTune(stepFrom(freqMhz * 1e6, step, 1, aligned) / 1e6) }
    }
    if (editing) FrequencyDialog(freqMhz, stepHz, autoStep, onStepHz, aligned, onAligned, onDismiss = { editing = false }) { onTune(it); editing = false }
}

/** Type a frequency; below it, the step of the − and + buttons and whether taps land on whole steps (#1023). */
@Composable
fun FrequencyDialog(freqMhz: Double, stepHz: Double, autoStep: Double, onStepHz: (Double) -> Unit, aligned: Boolean, onAligned: (Boolean) -> Unit, onDismiss: () -> Unit, onDone: (Double) -> Unit) {
    var text by remember { mutableStateOf(String.format(Locale.US, "%.6f", freqMhz).trimEnd('0').trimEnd('.')) }
    val parsed = DeepLink.parseFreqMhz(text)
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text(stringResource(R.string.enter_frequency)) },
        text = {
            Column(Modifier.verticalScroll(rememberScrollState())) {
                TextBox(text, { text = it }, numeric = false, label = stringResource(R.string.frequency_mhz), onDone = { parsed?.let(onDone) })
                Label(stringResource(R.string.frequency_hint), Modifier.padding(top = 4.dp, bottom = 8.dp), size = TypeScale.CAPTION)
                if (parsed == null && text.isNotBlank()) Label(stringResource(R.string.frequency_invalid), color = LocalPalette.current.bad)
                val names = StepChoices.map { if (it == 0.0) stringResource(R.string.step_auto, stepText(autoStep)) else stepText(it) }
                Dropdown(names, StepChoices.indexOfFirst { it == stepHz }.coerceAtLeast(0), { onStepHz(StepChoices[it]) }, label = stringResource(R.string.step))
                CheckRow(stringResource(R.string.tap_steps_setting), aligned, onAligned, help = stringResource(R.string.tap_steps_help))
            }
        },
        confirmButton = { TextButton({ parsed?.let(onDone) }, enabled = parsed != null) { Text(stringResource(R.string.ok)) } },
        dismissButton = { TextButton(onDismiss) { Text(stringResource(R.string.close)) } },
    )
}
