// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.itemsIndexed
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.KeyValue
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.R
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.model.Telemetry
import io.github.adswill.onair.ui.ReceiverViewModel

/** What the receiver says about the signal, for every mode: the mode's facts as name and value, one per line. */
object SignalPanel : ModePanel {
    override val id = "signal"
    override val order = 0
    override val place = PanelPlace.LISTEN
    @Composable override fun title() = stringResource(R.string.panel_signal)
    override fun appliesTo(ctx: PanelContext) = true

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val p = LocalPalette.current
        val t by vm.telemetry.collectAsStateWithLifecycle()
        val facts = facts(t)
        LazyColumn(modifier, contentPadding = PaddingValues(horizontal = 12.dp, vertical = 8.dp)) {
            val now = t
            if (now == null) item("wait") { Label(stringResource(R.string.results_waiting)) }
            else {
                if (now.linkNote.isNotEmpty()) item("note") { Text(now.linkNote, Modifier.padding(bottom = 6.dp), color = p.warn, fontFamily = Mono, fontSize = TypeScale.SMALL.sp) }
                if (now.summary.isNotEmpty()) item("summary") { Text(now.summary, Modifier.padding(bottom = 4.dp), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp) }
                itemsIndexed(facts, key = { i, _ -> i }) { _, f -> KeyValue(f.first, f.second) }
                if (facts.isEmpty() && now.summary.isEmpty()) item("none") { Label(stringResource(R.string.results_none)) }
            }
        }
    }

    @Composable
    private fun facts(t: Telemetry?): List<Pair<String, String>> {
        val g = t?.general
        val general = if (g == null) emptyList() else listOf(
            stringResource(R.string.general_squelch) to stringResource(if (g.squelchOpen) R.string.general_open else R.string.general_closed),
            stringResource(R.string.general_level) to "%.0f dBFS".format(g.levelDb),
            stringResource(R.string.general_audio) to "%.0f dBFS".format(g.audioDb),
        )
        return general + t?.cards.orEmpty()
    }
}
