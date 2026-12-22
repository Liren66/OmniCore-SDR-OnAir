// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.panels

import androidx.compose.foundation.ScrollState
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.itemsIndexed
import androidx.compose.foundation.rememberScrollState
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.Chip
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.Mono
import io.github.adswill.onair.PositionMap
import io.github.adswill.onair.R
import io.github.adswill.onair.Sans
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.hasPositions
import io.github.adswill.onair.model.ResultTable
import io.github.adswill.onair.ruleBelow
import io.github.adswill.onair.ui.ReceiverViewModel

/**
 * Every table of every mode: search, tap a column to sort by it (again to reverse), rows that scroll sideways together. Only the rows
 * on screen are built, so a list of hundreds costs no more than a short one. Tables with positions get a map on top, unless the mode
 * has the full-size map panel.
 */
object TablesPanel : ModePanel {
    override val id = "tables"
    override val order = 50
    @Composable override fun title() = stringResource(R.string.panel_tables)
    override fun appliesTo(ctx: PanelContext) = true

    @Composable
    override fun Content(vm: ReceiverViewModel, ctx: PanelContext, modifier: Modifier) {
        val t by vm.telemetry.collectAsStateWithLifecycle()
        val settings by vm.viewSettings.collectAsStateWithLifecycle()
        TablesContent(
            tables = t?.tables ?: emptyList(),
            modifier = modifier,
            standard = ctx.standard,
            mapConsent = settings.mapConsent,
            onMapConsent = vm::setMapConsent,
            onClearResults = { vm.clearResults() },
            onDabListen = { vm.dabListen(it) },
        )
    }
}

@Composable
internal fun TablesContent(
    tables: List<ResultTable>,
    modifier: Modifier = Modifier,
    standard: Int = 0,
    mapConsent: Boolean = false,
    onMapConsent: (Boolean) -> Unit = {},
    onClearResults: () -> Unit = {},
    onDabListen: (Int) -> Unit = {},
) {
    val p = LocalPalette.current
    var tabIx by rememberSaveable { mutableIntStateOf(0) }
    var query by rememberSaveable { mutableStateOf("") }
    var sortCol by rememberSaveable { mutableIntStateOf(-1) }
    var desc by rememberSaveable { mutableStateOf(false) }
    var picked by remember { mutableStateOf<String?>(null) }
    var opened by remember { mutableStateOf<String?>(null) }
    Column(modifier) {
        // no return out of the Column's content (#435: early returns from inline composable lambdas broke the slot table)
        if (tables.isEmpty()) Label(stringResource(R.string.panel_nothing), Modifier.padding(12.dp))
        else {
            val ix = tabIx.coerceIn(0, tables.size - 1)
            val tab = tables[ix]
            val scroll = remember(ix, tab.name) { ScrollState(0) }
            val det = detailsIndex(tab)
            val shown = remember(tab.cols) { shownCols(tab) }
            val oneCol = shown.size == 1                     // a list of text lines: full width and wrapped, nothing to scroll sideways
            val located = standard !in Std.mapped && hasPositions(tab)
            Column(Modifier.padding(horizontal = 12.dp)) {
                if (tables.size > 1) Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    tables.forEachIndexed { i, x -> Chip(x.name, selected = ix == i) { tabIx = i; sortCol = -1; picked = null; opened = null } }
                }
                PanelSearch(query, { query = it })
            }
            if (located) PositionMap(listOf(tab), picked, { picked = it }, mapConsent, onMapConsent, Modifier.fillMaxWidth().height(240.dp).padding(top = 6.dp))
            val rows = remember(tab, query, sortCol, desc) { sortRows(filterRows(tab.rows, query), sortCol, desc) }
            Row(Modifier.fillMaxWidth().padding(horizontal = 12.dp), verticalAlignment = Alignment.CenterVertically) {
                Label(stringResource(R.string.panel_count, rows.size, tab.rows.size), Modifier.weight(1f), size = TypeScale.CAPTION)
                Chip(stringResource(R.string.results_clear)) { onClearResults() }
            }
            if (det >= 0) Label(stringResource(R.string.panel_tap_details), Modifier.padding(horizontal = 12.dp), size = TypeScale.CAPTION)
            Row(Modifier.fillMaxWidth().background(p.header).ruleBelow(p.border).then(if (oneCol) Modifier else Modifier.horizontalScroll(scroll)), verticalAlignment = Alignment.CenterVertically) {
                shown.forEach { i ->
                    val c = tab.cols[i]
                    Text(
                        c + if (sortCol == i) (if (desc) " ▼" else " ▲") else "",
                        Modifier.clickable(role = Role.Button) { if (sortCol == i) desc = !desc else { sortCol = i; desc = false } }
                            .then(tableCell(c, oneCol)).heightIn(min = 40.dp).padding(vertical = 11.dp),
                        color = p.text, fontFamily = Sans, fontSize = TypeScale.SMALL.sp, maxLines = 1, overflow = TextOverflow.Ellipsis,
                    )
                }
            }
            if (rows.isEmpty()) Label(stringResource(R.string.panel_no_match), Modifier.padding(12.dp))
            else LazyColumn(Modifier.fillMaxSize()) {
                itemsIndexed(rows) { _, r ->
                    val dabId = if (standard == Std.DAB && tab.name == "Services" && tab.cell(r, "Type") == "DAB+")
                        tab.cell(r, "Id").toIntOrNull(16) else null
                    val hit = located && picked != null && r.firstOrNull() == picked
                    val detail = if (det >= 0) r.getOrElse(det) { "" } else ""
                    val key = if (detail.isNotEmpty()) rowKey(tab, r) else null
                    val open = key != null && key == opened
                    Column(Modifier.fillMaxWidth().background(if (hit || open) p.selected else p.window).ruleBelow(p.rule)
                        .then(if (key != null) Modifier.clickable(role = Role.Button) { opened = if (open) null else key } else Modifier)) {
                        Row(
                            Modifier.fillMaxWidth()
                                .then(if (dabId != null) Modifier.clickable(role = Role.Button) { onDabListen(dabId) } else Modifier)
                                .then(if (located) Modifier.clickable(role = Role.Button) { picked = if (hit) null else r.firstOrNull() } else Modifier)
                                .then(if (oneCol) Modifier else Modifier.horizontalScroll(scroll)).padding(vertical = 5.dp),
                        ) {
                            shown.forEach { c -> Text(r.getOrElse(c) { "" }, tableCell(tab.cols[c], oneCol), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp, maxLines = if (oneCol) 8 else 2) }
                        }
                        if (open) Text(detail, Modifier.fillMaxWidth().padding(horizontal = 12.dp, vertical = 6.dp), color = p.text, fontFamily = Mono, fontSize = TypeScale.SMALL.sp)
                    }
                }
            }
        }
    }
}

private fun tableCell(col: String, oneCol: Boolean): Modifier = if (oneCol) Modifier.fillMaxWidth().padding(horizontal = 12.dp) else Modifier.width(tableWidth(col)).padding(start = 12.dp)

private fun tableWidth(name: String): Dp = when (name) {
    "Message", "Text", "Info", "Comment", "Meaning", "From > To,Path" -> 260.dp
    "Name", "Callsign", "Registration", "Position" -> 140.dp
    "Pos", "Type" -> 125.dp
    else -> 96.dp
}
