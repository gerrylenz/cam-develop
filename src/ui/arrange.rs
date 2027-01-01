//! Milling: different parts side by side on the table — the list of parts
//! with their numbers and a top view in which the pieces are moved and turned
//! with the mouse. Loading writes the arrangement as one STEP and imports
//! that: planning, simulation, collision check and export then run over all
//! parts as over one ([`crate::cad::arrange`]). The window starts with what
//! lies on the table; „Datei hinzufügen“ does all of it without the window
//! ([`ArrangeWindow::add_files`]).

use crate::app::state::AppState;
use crate::cad::arrange::{self, HULL_SLACK_MM, PartAt, PartShape, hull_distance};
use crate::cam::nest::{self, NestPart, Nesting, SheetSettings};
use crate::i18n::units::UnitField;
use crate::scene::object::BodyRole;
use crate::ui::svg_icons::menu_entry;
use crate::ui::tips::Tip as _;
use eframe::egui;
use glam::{DMat4, DQuat, DVec2};
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, Sender, channel};

const RED: egui::Color32 = egui::Color32::from_rgb(230, 90, 80);

struct Row {
    file: PathBuf,
    turn: DQuat,
    part: PartShape,
}

impl Row {
    fn name(&self) -> String {
        self.file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()
    }
    fn bounds(&self) -> (DVec2, DVec2) {
        bounds(self.part.hull.iter().map(|p| DVec2::from(*p)))
    }
    /// Middle of the outline as it stands in the file: a piece turns about it.
    fn middle(&self) -> DVec2 {
        let (lo, hi) = self.bounds();
        (lo + hi) * 0.5
    }
}

fn bounds(p: impl Iterator<Item = DVec2>) -> (DVec2, DVec2) {
    p.fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| (lo.min(p), hi.max(p)))
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece {
    row: usize,
    angle_deg: f64,
    /// Where the middle of its outline lies on the area.
    middle: DVec2,
    /// Its first body in the loaded model, if it lies there already.
    was: Option<usize>,
}

enum Job {
    /// The parts of files; one more piece of each, or (in the window) of the
    /// new ones only.
    Read(Receiver<(PathBuf, Result<PartShape, String>)>, bool),
    /// What lies on the table.
    Model(Receiver<Result<Vec<(PartAt, PartShape)>, String>>),
    Nest(Receiver<Nesting>),
    Write(Receiver<Result<PathBuf, String>>),
}

/// What goes on by itself, for its messages.
#[derive(Clone, Copy, Default, PartialEq)]
enum Doing {
    #[default]
    Add,
    Remove,
    Move,
}

/// Bodies of the model at this path to take away, or to move.
struct Change {
    model: PathBuf,
    bodies: Vec<usize>,
    by: Option<DVec2>,
}

#[derive(Clone, Copy, PartialEq)]
enum Drag {
    /// All marked pieces, from where the pointer was.
    Move(DVec2),
    Turn,
    /// A frame drawn from here: marks the pieces in it.
    Frame(DVec2),
}

pub struct ArrangeWindow {
    pub open: bool,
    rows: Vec<Row>,
    pieces: Vec<Piece>,
    /// The marked pieces, the one marked last at the end.
    marked: Vec<usize>,
    drag: Option<Drag>,
    /// The area the pieces lie on (none: the machine's table).
    area: Option<DVec2>,
    gap: f64,
    /// How much wider than its part a raw block is (blocks of their own):
    /// new places are that much further apart.
    block: f64,
    /// Every part comes from a raw block of its own, made like this: their
    /// blocks must not meet either.
    blocks: Option<crate::cam::stock_spec::StockSpec>,
    /// The zero points of the control, read once per post script (its name).
    offsets: Option<(String, (usize, String))>,
    job: Option<Job>,
    message: Option<String>,
    /// What the top view shows; stays while a piece is dragged.
    view: (DVec2, DVec2),
    /// The model the pieces stand for, and its pose (none: no model).
    model: Option<(PathBuf, DMat4)>,
    /// The pieces as they were loaded.
    loaded: Vec<Piece>,
    /// How many bodies those have.
    known: usize,
    /// Read the model again before anything else.
    stale: bool,
    /// Files to put beside the model, and whether that is under way.
    add: Vec<PathBuf>,
    adding: bool,
    /// Parts to take away or to move, the same way.
    change: Option<Change>,
    doing: Doing,
    /// Where a body of the file just written lies on the table (its lower
    /// left corner): one part was moved, the others stay in their places.
    pub lies: Option<(PathBuf, usize, DVec2)>,
    /// First body of the part being moved, and how far.
    moved: Option<(usize, DVec2)>,
    /// The arrangement written last that no saved project needs: the next
    /// one takes its place.
    pub own: Option<PathBuf>,
    /// Roles the bodies had before, for the file just written.
    pub roles: Option<(PathBuf, Vec<Option<BodyRole>>)>,
}

impl Default for ArrangeWindow {
    fn default() -> Self {
        Self {
            open: false,
            rows: Vec::new(),
            pieces: Vec::new(),
            marked: Vec::new(),
            drag: None,
            area: None,
            gap: 15.0,
            block: 0.0,
            blocks: None,
            offsets: None,
            job: None,
            message: None,
            view: (DVec2::ZERO, DVec2::ONE),
            model: None,
            loaded: Vec::new(),
            known: 0,
            stale: false,
            add: Vec::new(),
            adding: false,
            change: None,
            doing: Doing::Add,
            lies: None,
            moved: None,
            own: None,
            roles: None,
        }
    }
}

/// `work` on a thread of its own, its answers through the channel.
fn spawn<T: Send + 'static>(ctx: &egui::Context, work: impl FnOnce(&Sender<T>, &egui::Context) + Send + 'static) -> Receiver<T> {
    let (tx, rx) = channel();
    let ctx = ctx.clone();
    std::thread::spawn(move || {
        work(&tx, &ctx);
        drop(tx);
        ctx.request_repaint();
    });
    rx
}

impl ArrangeWindow {
    fn place(&self, p: &Piece, q: [f64; 2]) -> DVec2 {
        DVec2::from_angle(p.angle_deg.to_radians()).rotate(DVec2::from(q) - self.rows[p.row].middle()) + p.middle
    }

    fn hull(&self, p: &Piece) -> Vec<DVec2> {
        self.rows[p.row].part.hull.iter().map(|q| self.place(p, *q)).collect()
    }

    fn count(&self, row: usize) -> usize {
        self.pieces.iter().filter(|p| p.row == row).count()
    }

    fn read(&mut self, files: Vec<PathBuf>, more: bool, ctx: &egui::Context) {
        if files.is_empty() || self.job.is_some() {
            return;
        }
        self.message = None;
        // A file that lies there already: laid as its pieces are.
        let files: Vec<(PathBuf, DQuat)> = files
            .into_iter()
            .map(|f| f.canonicalize().unwrap_or(f))
            .map(|f| {
                let turn = self.rows.iter().find(|r| r.file == f).map_or(DQuat::IDENTITY, |r| r.turn);
                (f, turn)
            })
            .collect();
        self.job = Some(Job::Read(spawn(ctx, move |tx, ctx| {
            for (f, turn) in files {
                let part = arrange::read_part(&f, turn);
                if tx.send((f, part)).is_err() {
                    break;
                }
                ctx.request_repaint();
            }
        }), more));
    }

    /// Takes what the worker sent; a written arrangement is returned.
    fn poll(&mut self, area: DVec2) -> Option<PathBuf> {
        use std::sync::mpsc::TryRecvError::{Disconnected, Empty};
        loop {
            // Taken out, so that the rest of the window can be changed.
            match self.job.take()? {
                Job::Read(rx, more) => match rx.try_recv() {
                    Ok((file, Ok(part))) => {
                        match self.rows.iter().position(|r| r.file == file) {
                            // Read again: the pieces stay where they are.
                            Some(i) => {
                                self.rows[i].part = part;
                                if more {
                                    self.set_count(i, self.count(i) + 1, area);
                                }
                            }
                            None => {
                                self.rows.push(Row { file, turn: DQuat::IDENTITY, part });
                                self.set_count(self.rows.len() - 1, 1, area);
                            }
                        }
                        self.job = Some(Job::Read(rx, more));
                    }
                    Ok((file, Err(e))) => {
                        let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                        let all = self.message.take().map(|m| format!("{m}\n")).unwrap_or_default();
                        self.message = Some(format!("{all}{name}: {e}"));
                        self.job = Some(Job::Read(rx, more));
                    }
                    Err(Empty) => {
                        self.job = Some(Job::Read(rx, more));
                        return None;
                    }
                    Err(Disconnected) => return None,
                },
                Job::Model(rx) => {
                    match rx.try_recv() {
                        Ok(Ok(p)) => self.take_model(p, area),
                        Ok(Err(e)) => self.message = Some(e),
                        Err(Empty) => self.job = Some(Job::Model(rx)),
                        Err(Disconnected) => self.message = Some(t!("plasma.nest.failed").into()),
                    }
                    return None;
                }
                Job::Nest(rx) => {
                    match rx.try_recv() {
                        Ok(n) => self.take_layout(&n, area),
                        Err(Empty) => self.job = Some(Job::Nest(rx)),
                        Err(Disconnected) => self.message = Some(t!("plasma.nest.failed").into()),
                    }
                    return None;
                }
                Job::Write(rx) => {
                    match rx.try_recv() {
                        Ok(Ok(path)) => return Some(path),
                        Ok(Err(e)) => self.message = Some(e),
                        Err(Empty) => self.job = Some(Job::Write(rx)),
                        Err(Disconnected) => self.message = Some(t!("plasma.nest.failed").into()),
                    }
                    return None;
                }
            }
        }
    }

    /// Room a piece needs: other pieces' outlines at least so far away.
    pub(crate) fn clear(&self) -> f64 {
        self.gap + 2.0 * HULL_SLACK_MM
    }

    pub(crate) fn gap(&self) -> f64 {
        self.gap
    }

    /// Distance new places keep: raw blocks of their own stand free as well.
    fn apart(&self) -> f64 {
        self.clear() + self.block
    }

    /// The box a piece takes, with its raw block where it has its own.
    fn room(&self, p: &Piece) -> (DVec2, DVec2) {
        let hull = self.hull(p);
        self.blocks.as_ref().map_or_else(|| bounds(hull.iter().copied()), |s| s.block_box(&hull))
    }

    /// Per piece: beyond the area, or too close to another one.
    fn in_conflict(&self, area: DVec2) -> Vec<bool> {
        let hulls: Vec<Vec<DVec2>> = self.pieces.iter().map(|p| self.hull(p)).collect();
        let boxes: Vec<(DVec2, DVec2)> = hulls.iter().map(|h| bounds(h.iter().copied())).collect();
        let rooms: Option<Vec<(DVec2, DVec2)>> = self.blocks.is_some().then(|| self.pieces.iter().map(|p| self.room(p)).collect());
        // 1 µm: rounding of what lies exactly at the limit.
        let (clear, tiny) = (self.clear() - 1e-3, 1e-3);
        let mut bad: Vec<bool> = boxes.iter().map(|(lo, hi)| lo.min_element() < HULL_SLACK_MM - tiny || (area - *hi).min_element() < HULL_SLACK_MM - tiny).collect();
        for i in 0..hulls.len() {
            for j in 0..i {
                let apart = (boxes[i].0 - boxes[j].1).max(boxes[j].0 - boxes[i].1);
                let meet = rooms.as_ref().is_some_and(|r| (r[i].0 - r[j].1).max(r[j].0 - r[i].1).max_element() < -1e-6);
                if meet || apart.max_element() < clear && hull_distance(&hulls[i], &hulls[j]) < clear {
                    (bad[i], bad[j]) = (true, true);
                }
            }
        }
        bad
    }

    /// Pieces of `row` added at free places (or beside the area, where there
    /// is none) or taken away, the last ones first.
    fn set_count(&mut self, row: usize, n: usize, area: DVec2) {
        while self.count(row) > n {
            let last = self.pieces.iter().rposition(|p| p.row == row).unwrap();
            self.pieces.remove(last);
            self.marked.clear();
        }
        while self.count(row) < n {
            let angle_deg = self.pieces.iter().rfind(|p| p.row == row).map_or(0.0, |p| p.angle_deg);
            self.add_piece(row, angle_deg, area);
        }
    }

    /// One more piece of `row` at a free place, or beside the area.
    fn add_piece(&mut self, row: usize, angle_deg: f64, area: DVec2) {
        let mut piece = Piece { row, angle_deg, middle: DVec2::ZERO, was: None };
        let (from, to) = self.room(&piece);
        let size = to - from;
        let boxes: Vec<(DVec2, DVec2)> = self.pieces.iter().map(|p| self.room(p)).collect();
        let clear = self.apart();
        // Beside or behind a piece, or at the edge of the area.
        let starts = |k: usize| std::iter::once(HULL_SLACK_MM).chain(boxes.iter().map(move |b| b.1[k] + clear)).collect::<Vec<f64>>();
        let (xs, mut ys) = (starts(0), starts(1));
        ys.sort_by(f64::total_cmp);
        let mut free: Option<DVec2> = None;
        for (y, x) in ys.iter().flat_map(|y| xs.iter().map(move |x| (*y, *x))) {
            let (lo, hi) = (DVec2::new(x, y), DVec2::new(x, y) + size);
            let fits = (area - hi).min_element() >= HULL_SLACK_MM && boxes.iter().all(|b| (lo - b.1).max(b.0 - hi).max_element() >= clear - 1e-9);
            if fits && free.is_none_or(|f| (y, x) < (f.y, f.x)) {
                free = Some(lo);
            }
        }
        let beside = boxes.iter().map(|b| b.1.x).fold(area.x, f64::max) + clear;
        piece.middle = free.unwrap_or(DVec2::new(beside, 0.0)) - from;
        self.pieces.push(piece);
    }

    /// Of every marked piece one more, turned the same way; those are marked.
    fn duplicate_marked(&mut self, area: DVec2) {
        let mut of: Vec<usize> = std::mem::take(&mut self.marked);
        of.sort_unstable();
        for i in of {
            let Some(p) = self.pieces.get(i).copied() else { continue };
            self.add_piece(p.row, p.angle_deg, area);
            self.marked.push(self.pieces.len() - 1);
        }
    }

    /// Takes the marked pieces away and nothing else; a file none is left of
    /// goes with them.
    fn remove_marked(&mut self) {
        let marked = std::mem::take(&mut self.marked);
        let mut i = 0;
        self.pieces.retain(|_| {
            i += 1;
            !marked.contains(&(i - 1))
        });
        for row in (0..self.rows.len()).rev() {
            if self.count(row) == 0 {
                self.remove_row(row);
            }
        }
    }

    /// A click on piece `i` (`None`: beside them): marks it alone, with
    /// `add` it is added to the marked ones or taken from them.
    fn mark(&mut self, i: Option<usize>, add: bool) {
        match (i, add) {
            (Some(i), true) if self.marked.contains(&i) => self.marked.retain(|m| *m != i),
            (Some(i), true) => self.marked.push(i),
            (Some(i), false) => self.marked = vec![i],
            (None, true) => {}
            (None, false) => self.marked.clear(),
        }
    }

    /// The pieces of a file, from its name in the list.
    fn mark_row(&mut self, row: usize, add: bool) {
        let of: Vec<usize> = (0..self.pieces.len()).filter(|i| self.pieces[*i].row == row).collect();
        let all = of.iter().all(|i| self.marked.contains(i));
        self.marked.retain(|i| add && !of.contains(i));
        if !(add && all) {
            self.marked.extend(of);
        }
    }

    fn remove_row(&mut self, row: usize) {
        self.rows.remove(row);
        self.pieces.retain(|p| p.row != row);
        for p in &mut self.pieces {
            p.row -= usize::from(p.row > row);
        }
        self.marked.clear();
    }

    fn start_layout(&mut self, area: DVec2, ctx: &egui::Context) {
        // With raw blocks of their own a box as large as the block in every
        // quarter turn.
        let ring = |r: &Row| -> Vec<DVec2> {
            let hull: Vec<DVec2> = r.part.hull.iter().map(|p| DVec2::from(*p)).collect();
            let Some(spec) = &self.blocks else { return hull };
            let (lo, hi) = r.bounds();
            let mut more: f64 = 0.0;
            for quarter in 0..4 {
                let turned: Vec<DVec2> = hull.iter().map(|q| DVec2::from_angle(quarter as f64 * std::f64::consts::FRAC_PI_2).rotate(*q - r.middle())).collect();
                let ((a, b), (c, d)) = (spec.block_box(&turned), bounds(turned.iter().copied()));
                more = more.max((c - a).max(b - d).max_element());
            }
            let (lo, hi) = (lo - DVec2::splat(more), hi + DVec2::splat(more));
            vec![lo, DVec2::new(hi.x, lo.y), hi, DVec2::new(lo.x, hi.y)]
        };
        let parts: Vec<NestPart> = self.rows.iter().enumerate().map(|(i, r)| NestPart { rings: vec![ring(r)], count: self.count(i) }).collect();
        let sheet = SheetSettings { width: area.x, height: area.y, margin: HULL_SLACK_MM, step_deg: 90.0, share: false };
        let clear = self.apart();
        self.message = None;
        self.job = Some(Job::Nest(spawn(ctx, move |tx, _| {
            let _ = tx.send(nest::nest(&parts, &sheet, clear));
        })));
    }

    /// The first area of the layout; what found no room there lies beside it.
    fn take_layout(&mut self, n: &Nesting, area: DVec2) {
        let want: Vec<usize> = (0..self.rows.len()).map(|i| self.count(i)).collect();
        self.marked.clear();
        // Pieces of one part look the same: each keeps what it was.
        let mut was: Vec<Vec<Option<usize>>> = (0..self.rows.len()).map(|i| self.pieces.iter().filter(|p| p.row == i).map(|p| p.was).rev().collect()).collect();
        self.pieces = n
            .sheets
            .first()
            .into_iter()
            .flatten()
            .map(|p| Piece { row: p.part, angle_deg: p.angle_deg, middle: p.apply(self.rows[p.part].middle()), was: was[p.part].pop().flatten() })
            .collect();
        let left: Vec<String> = want.iter().enumerate().filter(|(i, n)| self.count(*i) < **n).map(|(i, n)| format!("{} × {}", n - self.count(i), self.rows[i].name())).collect();
        if !left.is_empty() {
            self.message = Some(t!("arrange.left", list = left.join(", ")).into());
        }
        for (i, n) in want.into_iter().enumerate() {
            let k = self.pieces.len();
            self.set_count(i, n, area);
            for p in &mut self.pieces[k..] {
                p.was = was[i].pop().flatten();
            }
        }
    }

    /// Everything as it lies on the table.
    fn take_model(&mut self, parts: Vec<(PartAt, PartShape)>, area: DVec2) {
        let mut first = 0;
        for (p, part) in parts {
            let row = self.rows.iter().position(|r| r.file == p.file && r.turn == p.turn).unwrap_or_else(|| {
                self.rows.push(Row { file: p.file.clone(), turn: p.turn, part });
                self.rows.len() - 1
            });
            let middle = DVec2::from_angle(p.angle_deg.to_radians()).rotate(self.rows[row].middle()) + DVec2::from(p.at);
            self.pieces.push(Piece { row, angle_deg: turned(p.angle_deg), middle, was: Some(first) });
            first += self.rows[row].part.bodies;
        }
        self.onto_area(area);
        self.loaded = self.pieces.clone();
        self.known = first;
    }

    /// All moved together onto the area, where they do not lie on it.
    fn onto_area(&mut self, area: DVec2) {
        let (lo, hi) = bounds(self.pieces.iter().flat_map(|p| self.hull(p)));
        let by = (DVec2::splat(HULL_SLACK_MM) - lo).max(DVec2::ZERO) - (hi - (area - DVec2::splat(HULL_SLACK_MM))).max(DVec2::ZERO);
        for p in &mut self.pieces {
            p.middle += by;
        }
    }

    /// Reads what lies on the table; the pieces there were are gone.
    fn start_model(&mut self, model: Option<(PathBuf, DMat4)>, ctx: &egui::Context) {
        (self.rows, self.pieces, self.loaded, self.known) = Default::default();
        (self.marked, self.drag, self.message, self.stale) = (Vec::new(), None, None, false);
        self.model = model.clone();
        if let Some((file, pose)) = model {
            self.job = Some(Job::Model(spawn(ctx, move |tx, _| {
                let _ = tx.send(arrange::model_pieces(&file, pose));
            })));
        }
    }

    /// Puts files beside the model and loads all of it; with the window open
    /// they only come into its list.
    pub fn add_files(&mut self, files: Vec<PathBuf>) {
        self.add.extend(files);
        (self.adding, self.doing) = (!self.open, Doing::Add);
        // Moved about in the window but not loaded: what lies on the table counts.
        self.stale |= self.adding && self.model.is_some() && self.pieces != self.loaded;
    }

    /// Takes the parts with these bodies (by their place in the file) off the
    /// table and loads what is left.
    pub fn drop_bodies(&mut self, bodies: Vec<usize>, model: PathBuf) {
        self.start_change(Change { model, bodies, by: None }, Doing::Remove);
    }

    /// Moves the part with these bodies by `by` [mm]; the others stay.
    pub fn move_bodies(&mut self, bodies: Vec<usize>, model: PathBuf, by: DVec2) {
        self.start_change(Change { model, bodies, by: Some(by) }, Doing::Move);
    }

    fn start_change(&mut self, change: Change, doing: Doing) {
        (self.change, self.doing) = (Some(change), doing);
        (self.open, self.adding) = (false, true);
        self.stale |= self.model.is_some() && self.pieces != self.loaded;
    }

    /// The piece of exactly these bodies lies `by` further on. Refused where
    /// that brings it, or another one, into conflict; what was too close to
    /// each other before may stay so.
    fn shift(&mut self, bodies: &[usize], by: DVec2, area: DVec2) -> Result<(), String> {
        let of = |p: &Piece| p.was.map_or(0..0, |w| w..w + self.rows[p.row].part.bodies);
        // The files changed since: read as one part.
        let i = self.pieces.iter().position(|p| of(p).eq(bodies.iter().copied())).ok_or_else(|| t!("arrange.move_unknown").to_string())?;
        let before = self.in_conflict(area);
        self.pieces[i].middle += by;
        self.onto_area(area);
        let after = self.in_conflict(area);
        if after[i] || after.iter().zip(&before).any(|(a, b)| *a && !*b) {
            return Err(t!("arrange.move_wrong", gap = crate::i18n::units::shown(format!("{:.1} mm", self.gap))));
        }
        Ok(())
    }

    /// The pieces with these bodies go. A piece of several bodies only whole.
    fn take_away(&mut self, bodies: &[usize]) -> Result<(), String> {
        let of = |p: &Piece| p.was.map_or(0..0, |w| w..w + self.rows[p.row].part.bodies);
        let goes: Vec<bool> = self.pieces.iter().map(|p| of(p).any(|b| bodies.contains(&b))).collect();
        if let Some(p) = self.pieces.iter().zip(&goes).find(|(p, g)| **g && !of(p).all(|b| bodies.contains(&b))).map(|p| p.0) {
            return Err(t!("arrange.one_file", file = self.rows[p.row].name()));
        }
        if goes.iter().all(|g| *g) || !goes.contains(&true) {
            return Err(t!("arrange.other_model").into());
        }
        let mut goes = goes.into_iter();
        self.pieces.retain(|_| !goes.next().unwrap_or(false));
        for row in (0..self.rows.len()).rev() {
            if self.count(row) == 0 {
                self.remove_row(row);
            }
        }
        self.marked.clear();
        Ok(())
    }

    pub fn busy(&self) -> bool {
        self.job.is_some() || self.adding || !self.add.is_empty()
    }

    /// The next step of what goes on by itself. An error ends it.
    fn go_on(&mut self, model: Option<(PathBuf, DMat4)>, area: DVec2, ctx: &egui::Context) -> Result<(), String> {
        if self.job.is_some() || !(self.open || self.adding) {
            return Ok(());
        }
        if self.stale || self.model != model {
            self.start_model(model, ctx);
        } else if self.adding && self.message.is_some() {
            (self.adding, self.stale) = (false, true);
            self.add.clear();
            self.change = None;
            return Err(self.message.take().unwrap_or_default());
        } else if let Some(c) = self.change.take() {
            // Another model by now: its bodies are others.
            let done = if self.model.as_ref().is_none_or(|m| m.0 != c.model) {
                Err(t!("arrange.other_model").into())
            } else if let Some(by) = c.by {
                self.shift(&c.bodies, by, area)
            } else {
                self.take_away(&c.bodies)
            };
            if let Err(e) = done {
                (self.adding, self.stale) = (false, true);
                return Err(e);
            }
            if let Some(by) = c.by {
                self.moved = c.bodies.first().map(|b| (*b, by));
                self.write(ctx);
            }
        } else if !self.add.is_empty() {
            let files = std::mem::take(&mut self.add);
            self.read(files, true, ctx);
        } else if self.adding {
            if self.in_conflict(area).contains(&true) {
                (self.adding, self.open) = (false, true);
                self.message = Some(t!("arrange.no_room").into());
            } else {
                self.start_writing(area, ctx);
            }
        }
        ctx.request_repaint();
        Ok(())
    }

    /// The arrangement at `path` was written: it is the model now. `before`:
    /// the roles of the bodies of the model it was made from.
    fn take_written(&mut self, path: &std::path::Path, before: &[BodyRole]) {
        let known = self.known;
        let mut roles = Vec::new();
        for p in &mut self.pieces {
            let n = self.rows[p.row].part.bodies;
            let was = p.was.replace(roles.len());
            roles.extend((0..n).map(|k| was.filter(|_| before.len() == known).and_then(|w| before.get(w + k)).copied()));
        }
        self.roles = Some((path.to_path_buf(), roles));
        self.model = Some((path.to_path_buf(), DMat4::IDENTITY));
        self.own = Some(path.to_path_buf());
        self.loaded = self.pieces.clone();
        self.known = self.pieces.iter().map(|p| self.rows[p.row].part.bodies).sum();
        self.adding = false;
    }

    fn placed(&self) -> Vec<PartAt> {
        self.pieces
            .iter()
            .map(|p| PartAt { file: self.rows[p.row].file.clone(), hash: self.rows[p.row].part.hash.clone(), turn: self.rows[p.row].turn, angle_deg: p.angle_deg, at: self.place(p, [0.0, 0.0]).to_array() })
            .collect()
    }

    /// Writes the arrangement; not while a piece lies wrong.
    fn start_writing(&mut self, area: DVec2, ctx: &egui::Context) {
        if self.job.is_some() || self.pieces.is_empty() || self.in_conflict(area).contains(&true) {
            return;
        }
        self.write(ctx);
    }

    fn write(&mut self, ctx: &egui::Context) {
        let pieces = self.placed();
        // Only the one loaded: another may be needed yet.
        let instead = self.own.clone().filter(|o| self.model.as_ref().is_some_and(|m| m.0 == *o));
        self.message = None;
        self.job = Some(Job::Write(spawn(ctx, move |tx, _| {
            let _ = tx.send(arrange::write_parts(pieces, instead));
        })));
    }

    /// The top view; pieces are picked, moved, and turned by the handle of
    /// the marked one.
    fn top_view(&mut self, ui: &mut egui::Ui, area: DVec2, busy: bool) {
        if self.drag.is_none() {
            let all = self.pieces.iter().flat_map(|p| self.hull(p)).chain([DVec2::ZERO, area]);
            let (lo, hi) = bounds(all);
            let edge = (hi - lo).max_element() * 0.04;
            self.view = (lo - edge, hi + edge);
        }
        let (lo, size) = (self.view.0, self.view.1 - self.view.0);
        let w = ui.available_width().clamp(260.0, 760.0) as f64;
        let scale = (w / size.x).min(420.0 / size.y);
        let (rect, resp) = ui.allocate_exact_size(egui::vec2((size.x * scale) as f32, (size.y * scale) as f32), egui::Sense::click_and_drag());
        let to_screen = |q: DVec2| egui::pos2(rect.left() + ((q.x - lo.x) * scale) as f32, rect.bottom() - ((q.y - lo.y) * scale) as f32);
        let to_area = |p: egui::Pos2| lo + DVec2::new((p.x - rect.left()) as f64, (rect.bottom() - p.y) as f64) / scale;
        // The handle stands a little outside the piece, on its own +Y side.
        let handle = |s: &Self, p: &Piece| {
            let (a, b) = s.rows[p.row].bounds();
            let up = DVec2::from_angle(p.angle_deg.to_radians()).perp();
            to_screen(p.middle + up * ((b.y - a.y) * 0.5)) + egui::vec2(up.x as f32, -up.y as f32) * 16.0
        };
        let mut frame: Option<egui::Rect> = None;
        let add = ui.input(|i| i.modifiers.command || i.modifiers.shift);
        if !busy {
            let hit = |s: &Self, at: egui::Pos2| {
                let q = to_area(at);
                s.pieces.iter().rposition(|p| crate::geometry::polygon::contains(&s.hull(p).iter().map(|v| (v.x, v.y)).collect::<Vec<_>>(), (q.x, q.y)))
            };
            if resp.drag_started_by(egui::PointerButton::Primary) {
                if let Some(at) = ui.input(|i| i.pointer.press_origin()) {
                    if matches!(self.marked[..], [i] if handle(self, &self.pieces[i]).distance(at) < 9.0) {
                        self.drag = Some(Drag::Turn);
                    } else if let Some(i) = hit(self, at) {
                        // One of the marked ones takes all of them along.
                        if !self.marked.contains(&i) {
                            self.mark(Some(i), add);
                        }
                        self.drag = Some(Drag::Move(to_area(at)));
                    } else {
                        self.mark(None, add);
                        self.drag = Some(Drag::Frame(to_area(at)));
                    }
                }
            } else if resp.clicked() {
                let at = resp.interact_pointer_pos().and_then(|at| hit(self, at));
                self.mark(at, add);
            } else if resp.secondary_clicked() {
                // On a marked one: the menu is for all of them.
                let at = resp.interact_pointer_pos().and_then(|at| hit(self, at));
                if at.is_none_or(|i| !self.marked.contains(&i)) {
                    self.mark(at, false);
                }
            }
            if let (Some(d), Some(at)) = (self.drag, resp.interact_pointer_pos()) {
                match d {
                    Drag::Move(from) => {
                        for i in &self.marked {
                            self.pieces[*i].middle += to_area(at) - from;
                        }
                        self.drag = Some(Drag::Move(to_area(at)));
                    }
                    Drag::Frame(from) => {
                        let (lo, hi) = (from.min(to_area(at)), from.max(to_area(at)));
                        frame = Some(egui::Rect::from_two_pos(to_screen(from), at));
                        if resp.drag_stopped() {
                            for i in 0..self.pieces.len() {
                                let (a, b) = bounds(self.hull(&self.pieces[i]).into_iter());
                                if a.cmpge(lo).all() && b.cmple(hi).all() && !self.marked.contains(&i) {
                                    self.marked.push(i);
                                }
                            }
                        }
                    }
                    Drag::Turn => if let Some(i) = self.marked.first().copied() {
                        let v = to_area(at) - self.pieces[i].middle;
                        if v.length() * scale > 4.0 {
                            self.pieces[i].angle_deg = snapped(v.y.atan2(v.x).to_degrees() - 90.0);
                        }
                    },
                }
            }
        }
        if !resp.dragged() || busy {
            self.drag = None;
        }
        // Right click on a piece: its menu.
        if !busy && !self.marked.is_empty() {
            let mut act = None;
            resp.context_menu(|ui| {
                act = marked_buttons(ui, self.marked.len());
                if act.is_some() {
                    ui.close_menu();
                }
            });
            self.act(act, area);
        }
        let painter = ui.painter_at(rect);
        let v = ui.visuals();
        painter.rect_filled(rect, 0.0, v.extreme_bg_color);
        let table = egui::Rect::from_two_pos(to_screen(DVec2::ZERO), to_screen(area));
        painter.rect_stroke(table, 0.0, v.widgets.noninteractive.fg_stroke, egui::StrokeKind::Inside);
        let bad = self.in_conflict(area);
        for (i, p) in self.pieces.iter().enumerate() {
            let picked = self.marked.contains(&i);
            let color = if bad[i] { RED } else { crate::ui::theme::tokens().select };
            let hull: Vec<egui::Pos2> = self.hull(p).into_iter().map(to_screen).collect();
            painter.add(egui::Shape::convex_polygon(hull, color.gamma_multiply(if picked { 0.30 } else { 0.12 }), egui::Stroke::new(if picked { 2.0_f32 } else { 1.0 }, color)));
            if self.blocks.is_some() {
                let (a, b) = self.room(p);
                painter.rect_stroke(egui::Rect::from_two_pos(to_screen(a), to_screen(b)), 0.0, egui::Stroke::new(1.0_f32, color.gamma_multiply(0.6)), egui::StrokeKind::Middle);
            }
            for l in &self.rows[p.row].part.lines {
                painter.add(egui::Shape::line(l.iter().map(|q| to_screen(self.place(p, *q))).collect(), egui::Stroke::new(1.0_f32, color.gamma_multiply(0.7))));
            }
            if self.marked == [i] {
                let at = handle(self, p);
                painter.line_segment([to_screen(p.middle), at], egui::Stroke::new(1.0_f32, color));
                painter.circle_filled(at, 5.0, color);
            }
        }
        if let Some(f) = frame {
            let color = crate::ui::theme::tokens().select;
            painter.rect(f, 0.0, color.gamma_multiply(0.10), egui::Stroke::new(1.0_f32, color), egui::StrokeKind::Inside);
        }
        if let Some(i) = resp.hover_pos().filter(|_| self.drag.is_none()).and_then(|at| {
            let q = to_area(at);
            self.pieces.iter().rposition(|p| crate::geometry::polygon::contains(&self.hull(p).iter().map(|v| (v.x, v.y)).collect::<Vec<_>>(), (q.x, q.y)))
        }) {
            resp.on_hover_text(self.rows[self.pieces[i].row].name());
        }
    }

    /// What can be done with the marked pieces; of a single one its place and
    /// angle as numbers.
    fn marked_fields(&mut self, ui: &mut egui::Ui, area: DVec2) {
        ui.label(egui::RichText::new(t!("arrange.hint")).small().weak());
        let mut act = None;
        ui.horizontal(|ui| {
            act = marked_buttons(ui, self.marked.len());
            ui.label(egui::RichText::new(t!("arrange.marked", n = self.marked.len(), of = self.pieces.len())).weak());
        });
        self.act(act, area);
        let [i] = self.marked[..] else { return };
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new(self.rows[self.pieces[i].row].name()).strong());
            let lo = bounds(self.hull(&self.pieces[i]).into_iter()).0;
            for (k, name) in ["X", "Y"].into_iter().enumerate() {
                ui.label(name);
                let mut v = lo[k];
                if ui.add(egui::DragValue::new(&mut v).unit(" mm").speed(0.5)).on_hover_text(t!("arrange.corner")).changed() {
                    self.pieces[i].middle[k] += v - lo[k];
                }
            }
            let p = &mut self.pieces[i];
            ui.label("∠");
            ui.add(egui::DragValue::new(&mut p.angle_deg).range(-360.0..=360.0).suffix("°").speed(0.5)).tip(t!("arrange.angle_tip"));
            for (label, by) in [("⟲ 90°", 90.0), ("⟳ 90°", -90.0)] {
                if ui.button(label).tip(t!("arrange.turn_tip")).clicked() {
                    p.angle_deg = snapped(p.angle_deg + by);
                }
            }
        });
    }

    fn act(&mut self, act: Option<Act>, area: DVec2) {
        match act {
            Some(Act::Duplicate) => self.duplicate_marked(area),
            Some(Act::Remove) => self.remove_marked(),
            None => {}
        }
    }
}

#[derive(Clone, Copy)]
enum Act {
    Duplicate,
    Remove,
}

/// „Duplizieren“ and „Entfernen“ for the `n` marked pieces.
fn marked_buttons(ui: &mut egui::Ui, n: usize) -> Option<Act> {
    let mut act = None;
    for (icon, label, tip, a) in [
        ("duplicate", t!("arrange.duplicate"), t!("arrange.duplicate_piece_tip"), Act::Duplicate),
        ("delete", t!("arrange.remove"), t!("arrange.remove_piece_tip"), Act::Remove),
    ] {
        let button = ui.add_enabled(n > 0, menu_entry(ui.ctx(), Some(icon), label));
        if button.on_hover_text(tip).on_disabled_hover_text(t!("arrange.mark_first")).clicked() {
            act = Some(a);
        }
    }
    act
}

/// Whole degrees, held at the quarter turns; −180 < angle ≤ 180.
fn snapped(deg: f64) -> f64 {
    let quarter = (deg / 90.0).round() * 90.0;
    turned(if (deg - quarter).abs() <= 3.0 { quarter } else { deg.round() })
}

/// −180 < angle ≤ 180.
fn turned(deg: f64) -> f64 {
    let d = deg.rem_euclid(360.0);
    if d > 180.0 { d - 360.0 } else { d }
}

/// The window. Returns the STEP of the arrangement to import.
pub fn show(ctx: &egui::Context, state: &mut AppState, importing: bool) -> Option<PathBuf> {
    let table = state.cam.tool_library.machine.table_size;
    let table = DVec2::new(table[0], table[1]);
    let area = state.arrange.area.unwrap_or(table);
    let model = state.arranged_model();
    state.arrange.blocks = state.stock_spec.per_part.then(|| state.stock_spec.clone());
    state.arrange.block = if state.arrange.blocks.is_some() { 0.0 } else { state.block_over_part() };
    if let Some(path) = state.arrange.poll(area) {
        // Another model came in the meantime: that one stays.
        if importing || state.arrange.model != model {
            (state.arrange.adding, state.arrange.stale) = (false, true);
            state.status = t!("arrange.other_model").into();
            return None;
        }
        // Not into the middle of the table again.
        let lies = state.arrange.moved.take().and_then(|(body, by)| Some((path.clone(), body, state.body_corner(body)? + by)));
        state.arrange.lies = lies;
        let before: Vec<BodyRole> = state.body_role_records().iter().map(|r| r.role).collect();
        state.arrange.take_written(&path, &before);
        state.arrange.open = false;
        return Some(path);
    }
    if !importing {
        let (doing, title) = match state.arrange.doing {
            Doing::Add => (t!("arrange.adding"), t!("arrange.not_added_title")),
            Doing::Remove => (t!("arrange.removing"), t!("arrange.not_removed_title")),
            Doing::Move => (t!("arrange.moving"), t!("arrange.not_moved_title")),
        };
        if state.arrange.adding {
            state.status = doing.into();
        }
        if let Err(e) = state.arrange.go_on(model, area, ctx) {
            state.arrange.moved = None;
            state.status = format!("{title}: {e}");
            state.error_title = Some(title.into());
            state.error = Some(e);
            state.show_error_modal = true;
        }
    }
    if !state.arrange.open {
        return None;
    }
    let mut w = std::mem::take(&mut state.arrange);
    let mut open = true;
    let busy = w.job.is_some() || importing;
    egui::Window::new(t!("arrange.title")).id(egui::Id::new("arrange_window")).open(&mut open).collapsible(false).default_width(760.0).show(ctx, |ui| {
        let (mut mark, mut more) = (None, None);
        egui::ScrollArea::vertical().id_salt("arrange_parts").max_height(140.0).show(ui, |ui| {
            egui::Grid::new("arrange_list").num_columns(5).spacing([14.0, 4.0]).striped(true).show(ui, |ui| {
                if !w.rows.is_empty() {
                    for head in [t!("arrange.count"), t!("arrange.part"), t!("arrange.size")] {
                        ui.label(egui::RichText::new(head).small().weak());
                    }
                    ui.end_row();
                }
                for i in 0..w.rows.len() {
                    let mut n = w.count(i);
                    if ui.add_enabled(!busy, egui::DragValue::new(&mut n).range(1..=99).speed(0.1)).tip(t!("arrange.count_tip")).changed() {
                        w.set_count(i, n, area);
                    }
                    let (r, (lo, hi)) = (&w.rows[i], w.rows[i].bounds());
                    let all = w.pieces.iter().enumerate().all(|(k, p)| p.row != i || w.marked.contains(&k));
                    if ui.add_enabled(!busy, egui::SelectableLabel::new(all, r.name())).on_hover_text(format!("{}\n{}", t!("arrange.mark_row_tip"), r.file.display())).clicked() {
                        mark = Some(i);
                    }
                    ui.label(crate::i18n::units::shown(format!("{:.1} × {:.1} × {:.1} mm", hi.x - lo.x, hi.y - lo.y, r.part.height)));
                    ui.label(if r.part.bodies > 1 { t!("arrange.bodies", n = r.part.bodies).to_string() } else { String::new() });
                    if ui.add_enabled(!busy && n < 99, menu_entry(ui.ctx(), Some("duplicate"), t!("arrange.duplicate"))).on_hover_text(t!("arrange.duplicate_tip")).clicked() {
                        more = Some((i, n + 1));
                    }
                    ui.end_row();
                }
            });
        });
        if let Some((i, n)) = more {
            w.set_count(i, n, area);
        }
        if let Some(i) = mark {
            w.mark_row(i, ui.input(|i| i.modifiers.command || i.modifiers.shift));
        }
        if w.rows.is_empty() {
            ui.label(egui::RichText::new(t!("arrange.empty")).weak());
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new(t!("arrange.add"))).tip(t!("arrange.add_tip")).clicked() {
                w.read(crate::ui::dialogs::pick_part_files(), false, ctx);
            }
            if ui.add_enabled(!busy && !w.pieces.is_empty(), menu_entry(ui.ctx(), Some("nest"), t!("arrange.auto"))).tip(t!("arrange.auto_note")).clicked() {
                w.start_layout(area, ctx);
            }
            if w.job.is_some() {
                ui.spinner();
            }
        });
        ui.horizontal(|ui| {
            ui.label(t!("arrange.area")).tip(t!("arrange.area_tip"));
            let mut a = area;
            let mut changed = ui.add_enabled(!busy, egui::DragValue::new(&mut a.x).range(20.0..=12_000.0).unit(" mm").speed(1.0)).tip(t!("arrange.area_tip")).changed();
            ui.label("×");
            changed |= ui.add_enabled(!busy, egui::DragValue::new(&mut a.y).range(20.0..=6_000.0).unit(" mm").speed(1.0)).tip(t!("arrange.area_tip")).changed();
            if changed {
                w.area = Some(a);
            }
            if w.area.is_some() && ui.add_enabled(!busy, egui::Button::new(t!("arrange.as_table")).small()).tip(t!("arrange.as_table_tip")).clicked() {
                w.area = None;
            }
            ui.separator();
            ui.label(t!("arrange.gap")).tip(t!("arrange.gap_note"));
            ui.add_enabled(!busy, egui::DragValue::new(&mut w.gap).range(0.5..=500.0).unit(" mm").speed(0.2)).tip(t!("arrange.gap_note"));
        });
        // The same choice as in the stock window.
        ui.add_enabled(!busy, egui::Checkbox::new(&mut state.stock_spec.per_part, t!("arrange.own_block"))).tip(t!("arrange.own_block_tip"));
        if state.stock_spec.per_part && state.stock_spec.own_zero && w.pieces.len() > 6 {
            let post = &state.cam.tool_library.machine.post;
            if w.offsets.as_ref().is_none_or(|o| o.0 != *post) {
                w.offsets = Some((post.clone(), crate::app::commands::work_offsets(state)));
            }
            if let Some(why) = w.offsets.as_ref().and_then(|o| crate::app::commands::too_many_zeros(w.pieces.len(), &o.1)) {
                ui.colored_label(ui.visuals().warn_fg_color, why);
            }
        }
        if let Some(m) = &w.message {
            ui.colored_label(RED, m);
        }
        if w.rows.is_empty() {
            return;
        }
        w.top_view(ui, area, busy);
        ui.add_enabled_ui(!busy, |ui| w.marked_fields(ui, area));
        let wrong = w.in_conflict(area).contains(&true);
        if wrong {
            ui.colored_label(RED, t!("arrange.conflict"));
        }
        if ui.add_enabled(!busy && !wrong && !w.pieces.is_empty(), egui::Button::new(egui::RichText::new(t!("arrange.load")).strong())).tip(t!("arrange.load_note")).clicked() {
            w.start_writing(area, ctx);
        }
        ui.label(egui::RichText::new(t!("arrange.load_note")).small().weak());
    });
    w.open = open;
    state.arrange = w;
    None
}

#[cfg(test)]
#[path = "arrange_tests.rs"]
mod tests;
