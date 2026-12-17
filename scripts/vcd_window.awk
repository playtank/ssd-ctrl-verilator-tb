# Cut a VCD down to the time windows listed in a file.
#   awk -v WIN=<windows file> -f vcd_window.awk full.vcd > windowed.vcd
# WIN holds one "<start_ps> <end_ps>" pair per line (sorted, non-overlapping).
# At the start of every window the current value of every signal is written, so each
# window is self-contained when opened in a waveform viewer.
BEGIN {
    nw = 0
    while ((getline line < WIN) > 0) {
        split(line, a, " ")
        if (a[2] == "") continue
        ws[nw] = a[1] + 0; we[nw] = a[2] + 0; nw++
    }
    close(WIN)
    wi = 0; started = 0; inw = 0; hdr = 1; pending = 0; cur = 0
}
hdr {
    print
    if ($0 ~ /\$enddefinitions/) hdr = 0
    next
}
/^#/ {
    t = substr($0, 2) + 0
    while (wi < nw && we[wi] < t) { wi++; started = 0 }
    if (wi < nw && ws[wi] <= t && !started) {
        printf "#%d\n", ws[wi]
        for (k in val) print val[k]
        started = 1
    }
    cur = t
    inw = (wi < nw && ws[wi] <= t && t <= we[wi])
    pending = (inw && t != ws[wi])
    next
}
/^\$/ { next }
{
    if (substr($0, 1, 1) == "b" || substr($0, 1, 1) == "r") { split($0, f, " "); id = f[2] }
    else id = substr($0, 2)
    val[id] = $0
    if (inw) {
        if (pending) { printf "#%d\n", cur; pending = 0 }
        print
    }
}
