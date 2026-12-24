// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

package io.github.adswill.onair.ui.modes

import androidx.compose.foundation.ExperimentalFoundationApi
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.combinedClickable
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.Icon
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.res.stringArrayResource
import androidx.compose.ui.res.stringResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.heading
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import io.github.adswill.onair.Label
import io.github.adswill.onair.LocalPalette
import io.github.adswill.onair.LocalSpacing
import io.github.adswill.onair.ModeDef
import io.github.adswill.onair.ModeNotes
import io.github.adswill.onair.Modes
import io.github.adswill.onair.Mono
import io.github.adswill.onair.OnAirIconButton
import io.github.adswill.onair.OnAirIcons
import io.github.adswill.onair.PlainField
import io.github.adswill.onair.R
import io.github.adswill.onair.Sans
import io.github.adswill.onair.TypeScale
import io.github.adswill.onair.ruleBelow
import io.github.adswill.onair.ui.ReceiverViewModel
import java.util.Locale

/** At this sample rate (Hz) or more a mode rarely keeps up on a phone: a tag on the row, never a block. */
private const val HEAVY_RATE_HZ = 6e6

/** A mode group's name (generated with the mode list from the desktop's headings). */
@Composable
fun groupName(g: Int): String = stringArrayResource(R.array.mode_groups).getOrElse(g) { "" }

/**
 * The Modes page: a search field, then every mode under its group, one even row each. Holding a row opens its menu (favourite, hide,
 * and what the mode needs); the button beside the search holds the two filters.
 */
@Composable
fun ModePickerScreen(vm: ReceiverViewModel, onPicked: () -> Unit, modifier: Modifier = Modifier) {
    val st by vm.state.collectAsStateWithLifecycle()
    val s by vm.viewSettings.collectAsStateWithLifecycle()
    val ui by vm.ui.collectAsStateWithLifecycle()
    ModePickerContent(
        selected = st.modeIndex, favourites = ui.favourites, hidden = ui.hidden, hideUnused = ui.hideUnused, onlyCapable = ui.onlyCapable, openGroups = ui.openGroups,
        needsWide = { m -> st.needsWideRadio(m, s.source) }, minRateMsps = { m -> (st.tuningFor(m)?.minRate ?: 0.0) / 1e6 },
        heavy = { m -> (st.tuningFor(m)?.rate ?: 0.0) >= HEAVY_RATE_HZ },
        onPick = { vm.pickMode(it); onPicked() }, onFavourite = vm::toggleFavourite, onHide = vm::setHidden,
        onHideUnused = vm::setHideUnused, onOnlyCapable = vm::setOnlyCapable, onGroupOpen = vm::setGroupOpen, modifier = modifier,
    )
}

@Composable
fun ModePickerContent(
    selected: Int, favourites: Set<Int>, hidden: Set<Int>, hideUnused: Boolean, onlyCapable: Boolean,
    needsWide: (ModeDef) -> Boolean, minRateMsps: (ModeDef) -> Double, heavy: (ModeDef) -> Boolean = { false },
    onPick: (Int) -> Unit, onFavourite: (Int) -> Unit, onHide: (Int, Boolean) -> Unit, onHideUnused: (Boolean) -> Unit, onOnlyCapable: (Boolean) -> Unit,
    openGroups: Set<Int> = setOf(-1), onGroupOpen: (Int, Boolean) -> Unit = { _, _ -> },
    modifier: Modifier = Modifier,
) {
    val p = LocalPalette.current
    val names = stringArrayResource(R.array.mode_names).toList()
    val blurbs = stringArrayResource(R.array.mode_subs).toList()
    val keys = stringArrayResource(R.array.mode_keys).toList()
    var query by rememberSaveable { mutableStateOf("") }
    var closedHere by rememberSaveable { mutableStateOf(emptyList<Int>()) }
    val collapsed = ModeFilter.collapsed(Modes.GROUPS, openGroups, Modes.all.getOrNull(selected)?.group, closedHere.toSet())
    var menu by remember { mutableStateOf(false) }
    val filter = PickerFilter(query, favourites, hidden, hideUnused, onlyCapable, collapsed)
    // ~120 modes: cheap enough to filter on every recomposition (which happens on typing and on a mode or source change, not per frame)
    val searchText = blurbs.mapIndexed { i, b -> b + " " + keys.getOrElse(i) { "" } }
    val rows = ModeFilter.rows(Modes.shown, Modes.GROUPS, names, searchText, filter, selected) { !needsWide(it) }
    Column(modifier.background(p.window)) {
        Row(Modifier.fillMaxWidth().heightIn(min = 52.dp).background(p.panel).ruleBelow(p.border).padding(start = 12.dp, end = 4.dp), verticalAlignment = Alignment.CenterVertically) {
            Icon(OnAirIcons.Search, contentDescription = null, tint = p.muted, modifier = Modifier.padding(end = 10.dp).size(18.dp))
            Box(Modifier.weight(1f).heightIn(min = LocalSpacing.current.touch), contentAlignment = Alignment.CenterStart) {
                PlainField(query, { query = it }, stringResource(R.string.search_modes), stringResource(R.string.search_modes_hint))
            }
            if (query.isNotEmpty()) OnAirIconButton(OnAirIcons.Close, stringResource(R.string.cd_clear_search), framed = false) { query = "" }
            Box {
                OnAirIconButton(OnAirIcons.Sliders, stringResource(R.string.mode_filters), framed = false, tint = if (onlyCapable) p.accent else p.text) { menu = true }
                DropdownMenu(menu, { menu = false }) {
                    FilterItem(stringResource(R.string.filter_show_hidden), !hideUnused) { onHideUnused(!it) }
                    FilterItem(stringResource(R.string.filter_only_capable), onlyCapable, onOnlyCapable)
                }
            }
        }
        if (rows.isEmpty()) Label(stringResource(R.string.no_modes_match), Modifier.padding(16.dp))
        LazyColumn(Modifier.fillMaxSize()) {
            items(rows, key = { it.key }, contentType = { it is PickerRow.Header }) { row ->
                when (row) {
                    is PickerRow.Header -> GroupRow(row) {
                        val open = row.group in collapsed
                        closedHere = if (open) closedHere - row.group else closedHere + row.group
                        onGroupOpen(row.group, open)
                    }
                    is PickerRow.Mode -> {
                        val i = row.def.index
                        val wide = needsWide(row.def); val slow = heavy(row.def)
                        val rate = String.format(Locale.US, "%.1f", minRateMsps(row.def)).removeSuffix(".0")
                        val desktopOnly = row.def.note == ModeNotes.DESKTOP_ONLY
                        ModeRow(
                            names.getOrElse(i) { "" }, blurbs.getOrElse(i) { "" }, selected == i, favourite = i in favourites, hidden = i in hidden,
                            tag = when {
                                desktopOnly -> stringResource(R.string.tag_desktop)
                                wide -> stringResource(R.string.tag_rate, rate)
                                slow -> stringResource(R.string.tag_heavy)
                                else -> ""
                            },
                            notes = listOfNotNull(
                                if (wide) stringResource(R.string.needs_wide_radio, rate) else null,
                                if (slow) stringResource(R.string.mode_note_heavy) else null,
                                ModeNotes.text(row.def.note)?.let { stringResource(it) },
                            ),
                            canPick = !desktopOnly, onPick = { onPick(i) }, onFavourite = { onFavourite(i) },
                            // hiding a mode means it should go, so the list stops showing hidden ones
                            onHide = { on -> onHide(i, on); if (on) onHideUnused(true) },
                        )
                    }
                }
            }
        }
    }
}

@Composable
private fun FilterItem(text: String, on: Boolean, onChange: (Boolean) -> Unit) {
    val p = LocalPalette.current
    val state = stringResource(if (on) R.string.state_on else R.string.state_off_plain)
    DropdownMenuItem(
        text = { Text(text, color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp) },
        trailingIcon = { if (on) Icon(OnAirIcons.Check, contentDescription = null, tint = p.accent, modifier = Modifier.size(18.dp)) },
        modifier = Modifier.semantics { stateDescription = state },
        onClick = { onChange(!on) },
    )
}

@Composable
private fun GroupRow(h: PickerRow.Header, onToggle: () -> Unit) {
    val p = LocalPalette.current
    val name = if (h.group < 0) stringResource(R.string.favourites) else groupName(h.group)
    val state = stringResource(if (h.collapsed) R.string.cd_collapsed else R.string.cd_expanded)
    Row(
        Modifier.fillMaxWidth().heightIn(min = 36.dp).background(p.header).ruleBelow(p.border).clickable(role = Role.Button, onClick = onToggle)
            .semantics(mergeDescendants = true) { heading(); stateDescription = state }.padding(horizontal = 12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(name, Modifier.weight(1f), color = p.text, fontFamily = Sans, fontSize = TypeScale.SMALL.sp, fontWeight = FontWeight.SemiBold)
        Text("${h.count}", color = p.muted, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp)
        Icon(if (h.collapsed) OnAirIcons.ChevronRight else OnAirIcons.ChevronDown, contentDescription = null, tint = p.muted, modifier = Modifier.padding(start = 8.dp).size(16.dp))
    }
}

@OptIn(ExperimentalFoundationApi::class)
@Composable
private fun ModeRow(
    name: String, blurb: String, sel: Boolean, favourite: Boolean, hidden: Boolean, tag: String, notes: List<String>, canPick: Boolean,
    onPick: () -> Unit, onFavourite: () -> Unit, onHide: (Boolean) -> Unit,
) {
    val p = LocalPalette.current
    var menu by remember { mutableStateOf(false) }
    Box {
        Row(
            Modifier.fillMaxWidth().heightIn(min = LocalSpacing.current.touch).background(if (sel) p.selected else p.window).ruleBelow(p.rule)
                .combinedClickable(role = Role.Button, onLongClickLabel = stringResource(R.string.mode_options), onLongClick = { menu = true }) { if (canPick) onPick() else menu = true }
                .semantics { selected = sel }.padding(horizontal = 12.dp, vertical = 4.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            Text(name, Modifier.width(136.dp).padding(end = 8.dp), color = if (hidden || !canPick) p.muted else p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp, fontWeight = FontWeight.Medium, maxLines = 2, overflow = TextOverflow.Ellipsis)
            Text(blurb, Modifier.weight(1f), color = if (sel) p.text else p.muted, fontFamily = Sans, fontSize = TypeScale.SMALL.sp, maxLines = 1, overflow = TextOverflow.Ellipsis)
            if (tag.isNotEmpty()) Text(tag, Modifier.padding(start = 8.dp), color = if (sel) p.text else p.muted, fontFamily = Mono, fontSize = TypeScale.CAPTION.sp, maxLines = 1)
        }
        DropdownMenu(menu, { menu = false }, modifier = Modifier.widthIn(max = 320.dp)) {
            for (n in listOf(blurb) + notes) if (n.isNotEmpty()) Label(n, Modifier.padding(horizontal = 12.dp, vertical = 6.dp))
            DropdownMenuItem(
                text = { Text(stringResource(if (favourite) R.string.mode_unfavourite else R.string.mode_favourite), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp) },
                onClick = { menu = false; onFavourite() },
            )
            DropdownMenuItem(
                text = { Text(stringResource(if (hidden) R.string.mode_unhide else R.string.mode_hide), color = p.text, fontFamily = Sans, fontSize = TypeScale.BODY.sp) },
                onClick = { menu = false; onHide(!hidden) },
            )
        }
    }
}
