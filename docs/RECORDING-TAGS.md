# Recording tags and notes

Select a recording in **Decode > Recordings** to give it tags, a note or a star; the search box finds them (`tag:x`, `fav`, plain words). They are kept in
`recindex.json` in the recordings folder. Tags written by 5.2 and earlier (`.onair-tags.tsv`, described below) are taken over the first time.

The old file: one line per recording with the file name, tags and note, tab separated.

Code: `app/state/rec_tags.cpp` (pure), `app/panels/recmgr_ui.cpp`. Test: `rec_tags` (`tests/app/test_rec_tags.cpp`).
