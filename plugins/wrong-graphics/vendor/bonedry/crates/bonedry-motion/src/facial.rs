//! Procedural Facial Animation Engine:
//! `blink_cycle` (asymmetric fast-close / soft-open eye blinks) and `lip_sync`
//! (deterministic grapheme-to-viseme jaw/mouth synthesis for glTF 2.0 morphs & 2D slot swaps).

use bonedry_core::{Clip, Clip2D, FacialTrack, SlotSwap2D};

fn ensure_facial(facial: &mut Option<FacialTrack>, nf: usize) -> &mut FacialTrack {
    let f = facial.get_or_insert_with(FacialTrack::default);
    if f.blink_weights.len() < nf {
        f.blink_weights.resize(nf, 0.0);
    }
    if f.jaw_open.len() < nf {
        f.jaw_open.resize(nf, 0.0);
    }
    if f.mouth_smile.len() < nf {
        f.mouth_smile.resize(nf, 0.0);
    }
    if f.visemes.len() < nf {
        f.visemes.resize(nf, "rest".to_string());
    }
    f
}

fn fill_blinks(fac: &mut FacialTrack, times: &[f64], interval_s: f64, blink_dur_s: f64, phase_s: f64) {
    let period = interval_s.max(0.35);
    let bdur = blink_dur_s.clamp(0.08, 0.35);
    let close_t = bdur * 0.35; // fast eyelid close, gentler open
    for (fi, &t) in times.iter().enumerate() {
        let local = (t + phase_s).rem_euclid(period);
        let w = if local < close_t {
            (local / close_t).clamp(0.0, 1.0)
        } else if local < bdur {
            1.0 - ((local - close_t) / (bdur - close_t)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        fac.blink_weights[fi] = fac.blink_weights[fi].max(w as f32);
    }
}

fn char_to_viseme(ch: char) -> (&'static str, f32, f32) {
    match ch.to_ascii_lowercase() {
        'a' => ("A", 0.92, 0.25),
        'e' => ("E", 0.58, 0.78),
        'i' | 'y' => ("I", 0.38, 0.85),
        'o' => ("O", 0.82, 0.05),
        'u' | 'w' => ("U", 0.52, 0.0),
        'm' | 'b' | 'p' => ("M", 0.04, 0.10),
        'f' | 'v' => ("F", 0.22, 0.35),
        'c' | 'd' | 'g' | 'h' | 'j' | 'k' | 'l' | 'n' | 'q' | 'r' | 's' | 't' | 'x' | 'z' => {
            ("E", 0.32, 0.30)
        }
        _ => ("rest", 0.0, 0.10),
    }
}

fn fill_lip_sync(fac: &mut FacialTrack, times: &[f64], text: &str, start_time: f64, cps: f64) {
    let chars: Vec<char> = text.chars().collect();
    if chars.is_empty() {
        return;
    }
    let rate = cps.clamp(2.0, 24.0);
    let step = 1.0 / rate;
    for (fi, &t) in times.iter().enumerate() {
        let lt = t - start_time;
        if lt < 0.0 {
            continue;
        }
        let idx = (lt / step).floor() as usize;
        if idx >= chars.len() {
            continue;
        }
        let u = (lt - (idx as f64) * step) / step;
        // Smooth bell envelope inside each phoneme slot
        let env = (std::f64::consts::PI * u.clamp(0.0, 1.0)).sin() as f32;
        let (vis, jaw, smile) = char_to_viseme(chars[idx]);
        fac.jaw_open[fi] = (fac.jaw_open[fi] + jaw * (0.35 + 0.65 * env)).min(1.0);
        fac.mouth_smile[fi] = (fac.mouth_smile[fi] + smile * (0.4 + 0.6 * env)).min(1.0);
        fac.visemes[fi] = vis.to_string();
    }
}

/// Apply natural asymmetric procedural eye-blink weights to a 3D `Clip` (exported as glTF morph targets).
pub fn apply_blink_cycle_3d(clip: &mut Clip, interval_s: f64, blink_dur_s: f64, phase_s: f64) {
    let nf = clip.num_frames();
    let fac = ensure_facial(&mut clip.facial, nf);
    fill_blinks(fac, &clip.times, interval_s, blink_dur_s, phase_s);
}

/// Apply text-driven viseme lip-sync to a 3D `Clip` (exported as glTF `jaw_open`/`smile` morphs).
pub fn apply_lip_sync_3d(clip: &mut Clip, text: &str, start_time: f64, chars_per_sec: f64) {
    let nf = clip.num_frames();
    let fac = ensure_facial(&mut clip.facial, nf);
    fill_lip_sync(fac, &clip.times, text, start_time, chars_per_sec);
}

/// Apply natural eye-blink weights AND `slot_eyes` `SlotSwap2D` transitions to a 2D `Clip2D`.
pub fn apply_blink_cycle_2d(clip: &mut Clip2D, interval_s: f64, blink_dur_s: f64, phase_s: f64) {
    let nf = clip.num_frames();
    let fac = ensure_facial(&mut clip.facial, nf);
    fill_blinks(fac, &clip.times, interval_s, blink_dur_s, phase_s);
    let mut prev_closed = false;
    for (fi, &t) in clip.times.iter().enumerate() {
        let closed = clip.facial.as_ref().unwrap().blink_weights[fi] > 0.45;
        if fi == 0 || closed != prev_closed {
            clip.slot_swaps.push(SlotSwap2D {
                time: t,
                slot: "slot_eyes".into(),
                attachment: if closed { "eyes_closed".into() } else { "eyes_open".into() },
            });
            prev_closed = closed;
        }
    }
}

/// Apply text-driven viseme lip-sync AND `slot_mouth` `SlotSwap2D` transitions to a 2D `Clip2D`.
pub fn apply_lip_sync_2d(clip: &mut Clip2D, text: &str, start_time: f64, chars_per_sec: f64) {
    let nf = clip.num_frames();
    let fac = ensure_facial(&mut clip.facial, nf);
    fill_lip_sync(fac, &clip.times, text, start_time, chars_per_sec);
    let mut prev_vis = String::new();
    for (fi, &t) in clip.times.iter().enumerate() {
        let vis = clip.facial.as_ref().unwrap().visemes[fi].clone();
        if fi == 0 || vis != prev_vis {
            clip.slot_swaps.push(SlotSwap2D {
                time: t,
                slot: "slot_mouth".into(),
                attachment: format!("mouth_{vis}"),
            });
            prev_vis = vis;
        }
    }
}
