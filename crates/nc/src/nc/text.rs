//! Testo dei programmi ISO: commenti tra parentesi (anche annidate) e dopo ';'.

pub struct Stripped { pub code: String, pub comment: String }

pub fn strip_comments(raw: &str) -> Stripped {
    if !raw.contains(['(', ';']) { return Stripped { code: raw.trim().into(), comment: String::new() }; }
    let (mut code, mut comment, mut depth) = (String::new(), String::new(), 0usize);
    for (i, ch) in raw.char_indices() {
        if depth == 0 && ch == ';' {
            if !comment.is_empty() { comment.push(' '); }
            comment.push_str(raw[i + 1..].trim());
            break;
        }
        if ch == '(' { depth += 1; if depth == 1 { continue; } }
        if ch == ')' && depth > 0 { depth -= 1; if depth == 0 { comment.push(' '); continue; } }
        if depth > 0 { comment.push(ch) } else { code.push(ch) }
    }
    Stripped { code: code.trim().into(), comment: comment.trim().into() }
}
