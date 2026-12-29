//! Expansion of `.include` and `.lib` in a deck with generated drivers
//! (module docs of [`super`], external files). The child never opens these
//! files: it is sent the cards this expansion returns, the same ones the
//! deck checks then read.

use super::{deck_names, is_owned_line, Error};
use std::fs;
use std::path::{Path, PathBuf};

/// Deepest nesting of included files and selected sections.
const MAX_DEPTH: usize = 64;
/// Most files and sections loaded for one deck, repeats counted.
const MAX_LOADS: usize = 10_000;
/// Most bytes read for one deck, repeats counted.
const MAX_BYTES: u64 = 256 << 20;

/// A card with its continuations joined: as written on its first line, and
/// without comments.
struct Card<'a> {
    first: &'a str,
    text: String,
    continued: bool,
}

/// A directive that loads cards from a file, or that delimits a section.
enum Directive {
    Include(String),
    Select(String, String),
    Section(String),
    EndSection,
}

#[derive(Default)]
struct Expansion {
    deck: String,
    /// The files and sections being loaded, outermost first.
    open: Vec<(PathBuf, Option<String>)>,
    loads: usize,
    bytes: u64,
}

/// `netlist` with every `.include` and `.lib <file> <section>` replaced by
/// the cards it names, comments dropped and continuations joined. The first
/// line of the result is empty, in the place of the title. A relative path in
/// the netlist is taken from `base_dir`, and from the process's working
/// directory without one; a relative path in a file is taken from that
/// file's directory.
pub(super) fn expand(netlist: &str, base_dir: Option<&Path>) -> Result<String, Error> {
    let mut expansion = Expansion {
        deck: String::from("\n"),
        ..Expansion::default()
    };
    let cards = cards(netlist.lines().skip(1));
    expansion.cards(&cards, base_dir.unwrap_or(Path::new("")))?;
    Ok(expansion.deck)
}

pub(super) fn strip_comment(line: &str) -> &str {
    let line = line.split(['$', ';']).next().unwrap_or("");
    line.split("//").next().unwrap_or("").trim()
}

fn cards<'a>(lines: impl Iterator<Item = &'a str>) -> Vec<Card<'a>> {
    let mut cards: Vec<Card> = Vec::new();
    for raw in lines {
        let text = strip_comment(raw);
        if text.is_empty() || text.starts_with('*') {
            continue;
        }
        match (text.strip_prefix('+'), cards.last_mut()) {
            (Some(rest), Some(previous)) => {
                previous.text.push(' ');
                previous.text.push_str(rest.trim_start());
                previous.continued = true;
            }
            _ => cards.push(Card {
                first: raw.trim(),
                text: text.to_owned(),
                continued: false,
            }),
        }
    }
    cards
}

/// The next argument of a directive and what follows it. A quoted argument
/// keeps its spaces. `None` at the end of the line or at a comment, and an
/// error for a quote left open.
fn argument(rest: &str) -> Result<Option<(&str, &str)>, ()> {
    let rest = rest.trim_start();
    if rest.is_empty()
        || rest.starts_with(';')
        || rest.starts_with("//")
        || rest == "$"
        || rest.starts_with("$ ")
    {
        return Ok(None);
    }
    if let Some(quote) = rest.chars().next().filter(|&c| c == '"' || c == '\'') {
        return rest[1..].split_once(quote).map(Some).ok_or(());
    }
    let end = rest
        .find(|c: char| c.is_whitespace() || c == ';')
        .unwrap_or(rest.len());
    Ok(Some(rest.split_at(end)))
}

/// The directive on `card`, if it is one of `.inc*`, `.lib*` or `.endl`.
/// The child finds the first two by prefix, so a spelling the adapter does
/// not read as the child might is refused.
fn directive(card: &Card) -> Result<Option<Directive>, Error> {
    let name = deck_names(&card.text);
    let keyword = name
        .split_whitespace()
        .next()
        .unwrap_or("")
        .to_ascii_lowercase();
    if keyword == ".endl" {
        return Ok(Some(Directive::EndSection));
    }
    let include = keyword.starts_with(".inc");
    if !include && !keyword.starts_with(".lib") {
        return Ok(None);
    }
    let refused = || Error::UnsupportedDeckLine {
        line: card.text.clone(),
    };
    let written = card.first.split_whitespace().next().unwrap_or("");
    if card.continued || !written.eq_ignore_ascii_case(&keyword) || !(include || keyword == ".lib")
    {
        return Err(refused());
    }
    let mut arguments = Vec::new();
    let mut rest = &card.first[written.len()..];
    while let Some((value, after)) = argument(rest).map_err(|()| refused())? {
        // The child would substitute a variable or a home directory.
        if value.is_empty() || value.contains('$') || value.starts_with('~') {
            return Err(refused());
        }
        arguments.push(value.to_owned());
        rest = after;
    }
    let mut arguments = arguments.into_iter();
    let directive = match (include, arguments.next(), arguments.next()) {
        (true, Some(path), None) => Directive::Include(path),
        (false, Some(name), None) => Directive::Section(name),
        (false, Some(path), Some(section)) => Directive::Select(path, section),
        _ => return Err(refused()),
    };
    match arguments.next() {
        Some(_) => Err(refused()),
        None => Ok(Some(directive)),
    }
}

impl Expansion {
    /// Append `cards`, whose relative paths are taken from `dir`.
    fn cards(&mut self, cards: &[Card], dir: &Path) -> Result<(), Error> {
        for card in cards {
            match directive(card)? {
                Some(Directive::Include(path)) => self.load(&dir.join(path), None)?,
                Some(Directive::Select(path, section)) => {
                    self.load(&dir.join(path), Some(section))?
                }
                // A section's delimiters outside a selection of it.
                Some(Directive::Section(_) | Directive::EndSection) => {
                    return Err(Error::UnsupportedDeckLine {
                        line: card.text.clone(),
                    })
                }
                None if is_owned_line(&deck_names(&card.text)) => {
                    return Err(Error::UnsupportedDeckLine {
                        line: card.text.clone(),
                    })
                }
                // The child reads on past an `.end` in a file.
                None if card.text.eq_ignore_ascii_case(".end") => {}
                None => {
                    self.deck.push_str(&card.text);
                    self.deck.push('\n');
                }
            }
        }
        Ok(())
    }

    /// Append the file at `path`, or its `section`.
    fn load(&mut self, path: &Path, section: Option<String>) -> Result<(), Error> {
        let shown = path.display().to_string();
        let failed = |message: String| Error::IncludeFile {
            path: shown.clone(),
            message,
        };
        let canonical = fs::canonicalize(path).map_err(|error| failed(error.to_string()))?;
        let key = (canonical, section.as_deref().map(str::to_ascii_lowercase));
        if self.open.contains(&key) {
            return Err(Error::IncludeCycle {
                path: shown,
                section,
            });
        }
        // A pipe or a device could block or never end.
        let metadata = fs::metadata(path).map_err(|error| failed(error.to_string()))?;
        if !metadata.is_file() {
            return Err(failed("not a regular file".to_owned()));
        }
        self.loads += 1;
        self.bytes = self.bytes.saturating_add(metadata.len());
        if self.open.len() >= MAX_DEPTH || self.loads > MAX_LOADS || self.bytes > MAX_BYTES {
            return Err(failed(format!(
                "the deck passes the limit of {MAX_DEPTH} nested files, {MAX_LOADS} files or \
                 {MAX_BYTES} bytes"
            )));
        }
        let contents = fs::read(path).map_err(|error| failed(error.to_string()))?;
        let contents = String::from_utf8_lossy(&contents);
        let all = cards(contents.lines());
        let selected = match &section {
            None => &all[..],
            Some(name) => select(&all, name, &shown)?,
        };
        // Nothing precedes it here, as the child would join it to a card of
        // the file around it.
        if let Some(card) = selected.first().filter(|card| card.text.starts_with('+')) {
            return Err(Error::UnsupportedDeckLine {
                line: card.text.clone(),
            });
        }
        self.open.push(key);
        self.cards(selected, path.parent().unwrap_or(Path::new("")))?;
        self.open.pop();
        Ok(())
    }
}

/// The cards between `.lib <name>` and the next `.endl`. Nothing outside
/// them is read.
fn select<'c, 'a>(cards: &'c [Card<'a>], name: &str, path: &str) -> Result<&'c [Card<'a>], Error> {
    let missing = || Error::LibrarySection {
        path: path.to_owned(),
        section: name.to_owned(),
    };
    let start = cards
        .iter()
        .position(|card| {
            matches!(directive(card), Ok(Some(Directive::Section(found)))
                if found.eq_ignore_ascii_case(name))
        })
        .ok_or_else(missing)?;
    let body = &cards[start + 1..];
    let end = body
        .iter()
        .position(|card| matches!(directive(card), Ok(Some(Directive::EndSection))))
        .ok_or_else(missing)?;
    Ok(&body[..end])
}
