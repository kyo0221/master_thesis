# Figure map (regenerated graphs; panels are separate files)

Style: Nimbus Sans (same as draw.io), 10 pt labels, 9 pt ticks/legend, line 1.2; figsize = printed width, so include each file WITHOUT scaling (`\includegraphics{...}` with no width, or the width listed). Subcaption text goes under each panel in LaTeX. \textwidth = 5.9 in.
Old combined files (e.g. field_stop.pdf, sim_elements.pdf, ml_proc_time.pdf) remain in images/ unchanged in the old style until the .tex is rewired; they can then be deleted. Note: poppler prints "Mismatch between font type and embedded font file" for the Nimbus (CFF) PDFs; pdflatex/lualatex compile such a PDF without error (tested).

## Fig. 3.? `fig:teacher` (chapters/system.tex:92) -- Teacher paths at row anchors
Main caption: "Examples of the teacher paths at the row anchors" (unchanged)
- `ml_teacher_example_a.pdf` -- width 0.48\textwidth (2.83 in) -- subcaption: "Example 1"
- `ml_teacher_example_b.pdf` -- width 0.48\textwidth (2.83 in) -- subcaption: "Example 2"
- Legend (straight/left/right slots) is inside each file under the image; no in-image titles. Replaces `ml_teacher_example.pdf`.

## `fig:weather` (chapters/system.tex:99) -- Weather-converted images
Main caption: "Examples of the images with converted weather"
- `ml_weather_example_a.pdf` -- 0.32\textwidth (1.89 in, image only, no text) -- "Original"
- `ml_weather_example_b.pdf` -- 0.32\textwidth -- "Morning, sunny"
- `ml_weather_example_c.pdf` -- 0.32\textwidth -- "Noon, rainy"
- `ml_weather_example_d.pdf` -- 0.32\textwidth -- "Evening, cloudy"
- `ml_weather_example_e.pdf` -- 0.32\textwidth -- "Night, foggy"
- Layout 3+2 (or any width up to 0.48 since they are pure images and scale without text loss). Replaces `ml_weather_example.pdf`.

## `fig:ident_step_speed` (chapters/identification.tex:125) -- speed response
Main caption: "Speed command, wheel speed and fitted models (5.0 m/s)"
- `ident_step_speed.pdf` -- single graph, width 0.8\textwidth (4.72 in): use `\includegraphics{...}` WITHOUT width option (or width=0.8\textwidth, identical).
- Legend 4 items above the axes. No panel removed.

## `fig:proc_time` (chapters/identification.tex:216) -- processing time
Main caption: "Processing time distribution on the onboard computer"
- `ml_proc_time_a.pdf` -- 0.48\textwidth (2.83 in) -- "Path generation"
- `ml_proc_time_b.pdf` -- 0.48\textwidth -- "Path generation and smoothing"
- `ml_proc_time_c.pdf` -- 0.48\textwidth -- "Object detection"
- Legend (R1, B1, camera period) is in panel (a) only; the vertical "camera period" text was replaced by a legend entry. Layout 2+1 (or three rows).
- No panel removed; the body text (identification.tex:212) describes (a)-(c) and the dashed camera-period line, so the text there needs "(a)~(c)" kept; no change needed other than the dashed line now being labeled in the legend.

## Fork A: field figures (widths = actual PDF size in inches, bbox-tight; place at width = size, no scaling)

### fig:ident_layout (Fig. 4.1) — script tools/field1119/figs_extra1119.py ident
- images/field_ident_layout_a.pdf (2.73 in, ~0.46 tw): "Driving test A, 6.0 m/s"
- images/field_ident_layout_b.pdf (2.24 in + legend below, ~0.38 tw): "Driving test B, 5.5 m/s" (carries the 5-item legend)
- Main caption: "GNSS trajectories of the driving tests"
- Removed: 7 of 9 panels (A 3.0/4.0/4.5/5.0/5.5 m/s, B 2nd/3rd run). Body identification.tex:27 describes all 9 trajectories collectively ("A の6本とBの3本") and the colour classes; the individual panels are not discussed. Legend: "Other driving" (grey) and "start of the GNSS record" (black dot) entries dropped from legend to keep 5 items -> explain in caption/body (identification.tex:27 already does).
- Recommendation: keep 2 panels; if the text must show all 9, put them in the appendix.

### fig:jitter (Fig. 4.3) — figs_extra1119.py jitter
- images/field_jitter_a.pdf (4.31 in, 0.73 tw): "Distribution of the fluctuation (pooled over the red and blue courses)" — old (a)-(c) merged into ONE panel, 3 colours + Laplace fits (dashed).
- images/field_jitter_b.pdf (2.73 in, 0.46 tw): "Laplace scale of the non-tip rows"
- images/field_jitter_c.pdf (2.72 in): "95th percentile of the absolute fluctuation"
- images/field_jitter_d.pdf (2.72 in): "Frames with recognition distance below 6 m"
- Layout: a alone on first row; b, c, d: 3 at 0.31 tw is too small -> b+c side by side (0.48 each), d on its own row (or d beside nothing).
- Main caption: "Fluctuation of the generated path"
- Body identification.tex:164 refers to "(a)〜(c)" (per speed) and "(d)〜(f)" -> must be reworded to (a) distribution, (b) Laplace scale, (c) 95th percentile, (d) <6 m fraction. Marker shape (circle red / square blue) legend is in panel b; colour = speed as in panel a/x ticks.
- Panel-level b value text ("b = 0.048 m") removed from histograms (values are in body text line 164).

### fig:course_s (Fig. 5.1) — figs_extra1119.py course
- images/field_course_s_a.pdf (2.88 in, 0.49 tw): "Red course"
- images/field_course_s_b.pdf (2.88 in, 0.49 tw): "Blue course"
- Main caption: "Position along the lap on the courses"
- Legend reduced to 5 items per panel (a: trajectory, s ticks, start line, a_y>2.0, stop position; b: start line, a_y>2.0, three curve bands). "Direction of travel" legend entry dropped (arrows still drawn; mention in caption). Blue panel's legend omits trajectory/s-marker entries (same as a).

### fig:laptimes (Fig. 5.2)
- images/field_laptimes_a.pdf (2.73 in): "Red course"
- images/field_laptimes_b.pdf (2.73 in): "Blue course"
- Main caption: "Lap time of each lap versus the upper speed limit"
- Legend (3 items) lives inside each panel.

### fig:speed_vs_s (Fig. 5.3)
- images/field_speed_vs_s_a.pdf (4.43 in, 0.75 tw): "Red course"
- images/field_speed_vs_s_b.pdf (4.43 in, 0.75 tw): "Blue course" (grey bands = curve sections; body field_test.tex:66 mentions bands in (b))
- Stack vertically. Main caption: "Wheel speed versus position in the second lap"

### fig:traj_speed (Fig. 5.4)
- images/field_traj_speed_a.pdf (2.78 in): "Red course, 6.0 m/s (R60)"
- images/field_traj_speed_b.pdf (2.78 in): "Blue course, 6.0 m/s (B60a)"
- Each has its own horizontal colourbar (0-6 m/s, same scale).
- Removed 4 of 6 panels (R40, R50, B40a, B50a). Body field_test.tex:66 says "(a)〜(c) 赤, (d)〜(f) 青, 上限速度4.0,5.0,6.0 の順" but draws no specific conclusion from them -> reword to two panels. Recommendation: if 4.0 m/s must be shown, speed-vs-s (fig:speed_vs_s) already covers it.
- Main caption: "Second-lap trajectories colored by wheel speed"

### fig:decomp_bars (Fig. 5.5)
- images/field_decomp_bars.pdf (4.60 in, 0.78 tw): single figure.
- Legend split into two boxes (5 solid terms upper-left; hatched ΔT_track, ΔT_stop and T_lap upper-right) = 8 entries total but each box ≤5. In-bar numbers 9 pt (values >= 4.5 s only, unchanged).
- Main caption: "Breakdown of the second-lap time in six runs"

### fig:change (Fig. 5.6)
- images/field_change_a.pdf (4.32 in, 0.73 tw): "Red course"
- images/field_change_b.pdf (4.32 in): "Blue course"
- Main caption: "Change of each term from 4.0 to 6.0 m/s"

### fig:ts_B60a (Fig. 5.7)
- images/field_ts_B60a.pdf (4.60 in, 0.78 tw, aspect 4.6x3.0, was ~5.8x2.6): single. y-range raised to 7.8 for the in-axes legend.
- Main caption: "Velocity profiles of B60a in the second lap"

### fig:ay_vs_s (Fig. 5.8)
- images/field_ay_vs_s_a.pdf (4.60 in, 0.78 tw): "Red course, 6.0 m/s (R60)"
- images/field_ay_vs_s_b.pdf (4.60 in): "Blue course, 6.0 m/s (B60a)"
- Removed 4 of 6 panels (4.0 and 5.0 m/s for both courses). Body field_test.tex:150 says "左が赤, 右が青, 上から 4.0, 5.0, 6.0" and the text at :163 discusses exceedances for 6.0 m/s (R60 and B60a, max 3.35 m/s^2 of B60a) and, for blue, "4.0, 5.0 m/s でも分岐に超える" (:163) -> that last sentence loses its figure support; reword body or restore blue 4.0/5.0 panels.
- Main caption: "Lateral acceleration versus position, second lap at 6.0 m/s"

### fig:latdev (Fig. 5.9)
- images/field_latdev_a.pdf (4.32 in, 0.73 tw): "95th percentile and maximum of the lateral deviation"
- images/field_latdev_b.pdf (2.66 in, 0.45 tw): "Red course, lap 2"
- images/field_latdev_c.pdf (2.66 in, 0.45 tw): "Blue course, lap 2"
- Bar value labels (7 pt) removed; values are in body field_test.tex:165. Legend 5 items (3 speeds + solid/light meaning) in a. In b/c, dashed lines = the "b" repeat runs (unchanged, not in legend as before).
- Main caption: "Lateral deviation from the reference path"

### fig:stop (Fig. 5.10)
- images/field_stop_a.pdf (2.73 in): "R40 (4.0 m/s), lap 2"
- images/field_stop_b.pdf (2.73 in): "R60 (6.0 m/s), lap 2"
- images/field_stop_c.pdf (4.32 in, 0.73 tw): "Phase times of the nine stops" (carries 4-phase legend; the shading colours in a/b = same phases)
- Removed: R50 waveform. Body field_test.tex:178 lists "(a)〜(c) 代表の停止 R40,R50,R60 ... (d) 9回の停止" -> reword to (a),(b),(c). Recommendation: if R50 is needed, put it back as a third wave panel (script change trivial: loop ((0,4),(1,5),(2,6)) in stop_fig).
- Main caption: "Signal stops on the red course"

### fig:branch (Fig. 5.11)
- images/field_branch_a.pdf (2.59 in x 3.2): "Trajectories near the branch, lap 2"
- images/field_branch_b.pdf (2.74 in x 3.2): "Time from the command to the path switch"
- Legends 5 and 4 items, below each panel. "Curve section" legend entry dropped (shaded violet band; say in caption). x group labels "Intersec." abbreviated.
- Main caption: "Branch of the blue course"

## Chapter 6 (chapters/contribution.tex) figures. Widths = printed width of the file (inch, do not scale: use width=<value>in or the textwidth fraction in parentheses)

Stale: old combined files sim_course/sim_terms_vs_real/sim_laptime/sim_track_sign/sim_stop_wave/sim_settings/sim_speed_profile/sim_elements/sim_completion .png/.pdf (pre-restyle) remain in images/ and are no longer referenced.

### fig:sim_course (contribution.tex:36)
- sim_course_a.pdf, 2.73 in (0.46): "Red course"
- sim_course_b.pdf, 2.73 in (0.46): "Blue course"
- Main caption: "Simulation courses overlaid with real GNSS trajectories". Legend (below each panel) already inside the files. Nothing removed.

### fig:sim_terms (contribution.tex:102)
- sim_terms_vs_real_a.pdf, 4.6 in (0.78): "Red course (signal stop in each lap)"
- sim_terms_vs_real_b.pdf, 4.6 in (0.78): "Blue course"
- Stacked vertically (one per row). Main caption: "Simulation minus real, by term of the breakdown". Legend only in (a).
- Tick labels simplified: pmb term is $\Delta T_{p-b}$ and rest term $\Delta T_{p-b+t}$; the caption/body must define them: p-b = path minus branch, p-b+t = path minus branch plus track (body at contribution.tex:98 uses the long names).

### fig:sim_laptime (contribution.tex:130)
- sim_laptime_a.pdf, 2.83 in (0.48): "Red course (with signal stop)"
- sim_laptime_b.pdf, 2.83 in (0.48): "Blue course"
- Main caption: "Lap time of lap 2, simulation and real runs". Caption must say: circle = simulation mean, thin bar = range, thick bar = SD, square = real (legend shortened to "Simulation"/"Real runs"; the explanation was moved out of the image).

### fig:sim_track_sign (contribution.tex:151)
- sim_track_sign_a.pdf, 2.73 in (0.46): "One real curve entry"
- sim_track_sign_b.pdf, 2.73 in (0.46): "Mean and 10-90 % band"
- Main caption: "Speed at curve-entry deceleration, blue course 6.0 m/s". One legend per panel (a: 4 items, b: 3 items); the two legends are inside the axes now. In (a) $v_{\rm rec}$ is called "Real reference"; (b) dashed = reference speed.

### fig:sim_stop (contribution.tex:160)
- sim_stop_wave_a.pdf, 2.30 in: "4.0 m/s"
- sim_stop_wave_b.pdf, 1.80 in: "5.0 m/s"
- sim_stop_wave_c.pdf, 1.80 in: "6.0 m/s"
- Three panels in one row (2.3+1.8+1.8 = 5.9 in, use \hfill with zero/small gap or put \hspace{-0.3em}; (b),(c) have no y tick labels, share the scale with (a); y range -0.4..6.4 and x range -2..24 are set explicitly = same on all). Main caption: "Wheel speed at the signal stop, simulation and real". Legend in (a). Alternative: if the row is too tight, stack a/b/c vertically (not recommended).

### fig:sim_sens (contribution.tex:177)
- sim_sens.pdf, 5.90 in (1.0): single file, 3 columns sharing the y labels (a: lap time difference, b: time with a_y>2.0, c: Delta T_track difference; if subcaptions are wanted: "Lap time difference", "Time with a_y above 2.0 m/s^2", "Delta T_track difference" - but a single figure with the shared y labels is preferable; the axis labels carry this information).
- Main caption: "Effect of assumed and identified values, 6.0 m/s".
- Recommendation: 12 conditions x 3 quantities x 2 courses = 72 numbers; a table (Table tab:sens_cond already has the conditions in the appendix) would make exact values readable and the bars are small differences (<1 s). The graph is kept as the quick view; if the page budget allows, I recommend keeping the graph for the sign/size pattern and the numbers in the appendix table. Shortened condition names (e.g. "Image-to-path latency 0.14 s") - the full names are in the appendix table.

### fig:sim_settings (contribution.tex:194)
- sim_settings_a.pdf, 2.83 in (0.48): "Red course (no signal stop)"
- sim_settings_b.pdf, 2.83 in (0.48): "Blue course"
- Main caption: "Lap time with the settings changed, simulation". Caption: markers = simulation mean, bars = range, x = real (without signal stop). Legend names shortened ("No branch limit" = no route-command speed limit).

### fig:sim_speed (contribution.tex:225)
- sim_speed_profile_a.pdf, 4.60 in (0.78): "Curvature of the lane center"
- sim_speed_profile_b.pdf, 4.60 in (0.78): "Speed (median and 10-90th percentile band, 30 trials)"
- sim_speed_profile_c.pdf, 4.60 in (0.78): "Time saved relative to the standard setting (mean of 30 trials)"
- Stack vertically; all three share the same x axis range (0 to lap length) and the beige bands = branch curve and intersection curve (labelled in (a)). Main caption: "Speed and time saved on the blue course at 6.0 m/s". Nothing removed.

### fig:sim_elements (contribution.tex:258)
- sim_elements_lap_a.pdf 2.83 in (0.48): "Lap time difference, red course"
- sim_elements_lap_b.pdf 2.83 in (0.48): "Lap time difference, blue course"
- sim_elements_dev_a.pdf 2.83 in (0.48): "Maximum lateral deviation, red course"
- sim_elements_dev_b.pdf 2.83 in (0.48): "Maximum lateral deviation, blue course"
- sim_elements_legend.pdf 5.12 in: shared legend of the 6 conditions (place once below the 2x2 grid). 6 entries (not <=5; the 6 conditions are all the data). Judgment band (+-1.7 s) and the 1.5 m threshold are labelled directly in the panels; the caption must explain: open marker = few completed trials, line = mean, triangle (lower row) = worst trial.
- Main caption: "Lap time difference and maximum lateral deviation per condition". All 4 panels are discussed in body (contribution.tex:254), so none removed.

### fig:sim_completion (contribution.tex:265)
- sim_completion_a.pdf 3.54 in (0.6): "Red course" (carries the condition labels)
- sim_completion_b.pdf 2.24 in (0.38): "Blue course" (no y labels, same height 3.8 in; place side by side, 3.54+2.24 = 5.78 in)
- Main caption: "Completion rate of each condition (Wilson 95 % interval)". Counts k/n now 9 pt; legend (3 speeds) in (a).
