//! Moving one vehicle in a junction's queue to where it has to go, in one move.

use arrayvec::ArrayVec;

/// How far apart in a junction's queue two vehicles may be to be reasoned about
/// together: so long a stretch is unheard of.
pub(super) const SPAN: usize = 256;

/// Works out how to move the vehicle `x`th in `order` above every one it must go
/// before, each that `before` says, and below every one that must go before it,
/// each that `after` says: into `moved`, the new order of the stretch of it that
/// changes (see [`Lifted`]), for the caller to put in place.
///
/// Any other two are linked where `link(a, b)`, for `a` above `b`: `a` must
/// stay above it. The links run down the order, so close no cycle; with what is
/// asked of the `x`th they might.
///
/// The **group** is `x` and every vehicle that must be above it, by a chain of
/// links, in the stretch from the highest `x` must go before, or itself if none
/// is above it, down to the lowest that must go before it. The group moves to
/// the top of the stretch, in the order it had but for `x`, which goes last, and
/// the rest of the stretch follows in the order it had. One move does, whatever
/// is asked:
///
/// - `x` is above all it must go before, which are at the top of the stretch or
///   below it and not in the group, and below all that must go before it, which
///   are above the stretch or in the group.
/// - Every link holds: one broken would be from a vehicle the group passed to one
///   in the group, but then that vehicle would be in the group too.
/// - It is refused only if the group holds a vehicle `x` must go before: a
///   cycle, which no order has.
///
/// Also refused if the stretch is [`SPAN`] long or more.
pub(super) fn lift<T: Copy>(
    order: &[T],
    moved: &mut Vec<T>,
    x: usize,
    before: impl Fn(T) -> bool,
    after: impl Fn(T) -> bool,
    link: impl Fn(T, T) -> bool,
) -> Lifted {
    let top = (0..x).find(|&k| before(order[k])).unwrap_or(x);
    let bottom = (x + 1..order.len()).rev().find(|&k| after(order[k])).unwrap_or(x);
    if top == bottom {
        return Lifted::Holds;
    }
    if bottom - top >= SPAN {
        return Lifted::Refused;
    }
    // Which of the stretch are in the group.
    let mut group = [false; SPAN];
    group[x - top] = true;
    let mut stack = ArrayVec::<usize, SPAN>::new();
    stack.push(x);
    while let Some(k) = stack.pop() {
        // Those below it are only ever above it by being asked to be.
        let end = if k == x { bottom + 1 } else { k };
        for m in top..end {
            if group[m - top]
                || !(if k == x {
                    after(order[m])
                } else {
                    link(order[m], order[k])
                })
            {
                continue;
            }
            if before(order[m]) {
                return Lifted::Refused;
            }
            group[m - top] = true;
            stack.push(m);
        }
    }
    moved.clear();
    let stretch = || (top..=bottom).filter(|&k| k != x);
    moved.extend(stretch().filter(|&k| group[k - top]).map(|k| order[k]));
    moved.push(order[x]);
    moved.extend(stretch().filter(|&k| !group[k - top]).map(|k| order[k]));
    Lifted::From(top)
}

/// What came of a [`lift`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Lifted {
    /// The order already has it all.
    Holds,
    /// What was moved goes from this place on.
    From(usize),
    /// No order has it all.
    Refused,
}

#[cfg(test)]
mod test {
    use super::*;

    /// A queue of letters, the last asked about: `x` must go before each of
    /// `before` and after each of `after`, and the first of each pair of
    /// `links` must stay above the second.
    fn lifted(queue: &str, x: char, before: &str, after: &str, links: &[&str]) -> Option<String> {
        let mut order: Vec<char> = queue.chars().collect();
        let at = order.iter().position(|&c| c == x).unwrap();
        let link = |a: char, b: char| links.contains(&&*format!("{a}{b}"));
        let mut moved = Vec::new();
        match lift(
            &order,
            &mut moved,
            at,
            |c| before.contains(c),
            |c| after.contains(c),
            link,
        ) {
            Lifted::Refused => return None,
            Lifted::Holds => {}
            Lifted::From(top) => order[top..top + moved.len()].copy_from_slice(&moved),
        }
        Some(order.into_iter().collect())
    }

    #[test]
    fn a_vehicle_alone_passes_only_those_it_must() {
        assert_eq!(lifted("ABX", 'X', "A", "", &[]).unwrap(), "XAB");
        assert_eq!(lifted("ABXC", 'X', "B", "", &[]).unwrap(), "AXBC");
    }

    #[test]
    fn whoever_must_stay_ahead_goes_with_it_and_it_passes_all_it_must() {
        // L's place isn't taken from what X needs, as if the two and A only
        // swapped their places: X would be below B.
        assert_eq!(lifted("ABLX", 'X', "AB", "L", &[]).unwrap(), "LXAB");
        // By a chain of links too.
        assert_eq!(lifted("ALBMX", 'X', "A", "M", &["LM"]).unwrap(), "LMXAB");
    }

    #[test]
    fn it_goes_above_one_and_below_another_that_are_the_wrong_way_round() {
        assert_eq!(lifted("ACX", 'X', "A", "C", &[]).unwrap(), "CXA");
        assert_eq!(lifted("AXC", 'X', "A", "C", &[]).unwrap(), "CXA");
    }

    #[test]
    fn those_that_must_go_before_it_are_brought_above_it() {
        assert_eq!(lifted("XDCE", 'X', "", "CE", &["DE"]).unwrap(), "DCEX");
        assert_eq!(lifted("XDC", 'X', "", "C", &[]).unwrap(), "CXD");
    }

    #[test]
    fn a_cycle_is_refused() {
        assert_eq!(lifted("AX", 'X', "A", "A", &[]), None);
        assert_eq!(lifted("ABX", 'X', "A", "B", &["AB"]), None);
        assert_eq!(lifted("XAB", 'X', "A", "B", &["AB"]), None);
    }

    #[test]
    fn nothing_moves_where_the_order_already_has_it() {
        assert_eq!(lifted("CXA", 'X', "A", "C", &[]).unwrap(), "CXA");
    }

    /// Every queue of up to five, with every set of links and everything that
    /// could be asked: lifted exactly if some order has it all, by trying each,
    /// and into one that does.
    #[test]
    fn it_finds_an_order_exactly_when_there_is_one() {
        fn orders(n: usize) -> Vec<Vec<usize>> {
            if n == 0 {
                return vec![vec![]];
            }
            let insert = |o: Vec<usize>| {
                (0..n).map(move |at| {
                    let mut o = o.clone();
                    o.insert(at, n - 1);
                    o
                })
            };
            orders(n - 1).into_iter().flat_map(insert).collect()
        }
        let (mut done, mut refused) = (0, 0);
        for n in 1..=5usize {
            let orders = orders(n);
            for x in 0..n {
                // A bit for each pair of the others, and two for each other:
                // whether `x` must go before it, and after it.
                let pairs: Vec<(usize, usize)> = (0..n)
                    .flat_map(|k| (0..k).map(move |m| (m, k)))
                    .filter(|&(m, k)| m != x && k != x)
                    .collect();
                let bits = pairs.len() + 2 * n;
                for mask in 0u32..1 << bits {
                    let asked = |k: usize, by: usize| mask >> (pairs.len() + 2 * k + by) & 1 == 1;
                    if asked(x, 0) || asked(x, 1) {
                        continue;
                    }
                    let link = |m: usize, k: usize| {
                        pairs.iter().position(|&p| p == (m, k)).is_some_and(|i| mask >> i & 1 == 1)
                    };
                    let holds = |order: &[usize]| {
                        let mut place = [0; 5];
                        for (at, &v) in order.iter().enumerate() {
                            place[v] = at;
                        }
                        pairs.iter().all(|&(m, k)| !link(m, k) || place[m] < place[k])
                            && (0..n).filter(|&k| k != x).all(|k| {
                                (!asked(k, 0) || place[x] < place[k])
                                    && (!asked(k, 1) || place[k] < place[x])
                            })
                    };
                    let mut order: Vec<usize> = (0..n).collect();
                    let (before, after) = (|k| asked(k, 0), |k| asked(k, 1));
                    let mut moved = Vec::new();
                    let result = lift(&order, &mut moved, x, before, after, link);
                    if let Lifted::From(top) = result {
                        order[top..top + moved.len()].copy_from_slice(&moved);
                    }
                    if result == Lifted::Refused {
                        refused += 1;
                        assert!(!orders.iter().any(|o| holds(o)), "{n} {x} {mask:b}");
                    } else {
                        done += 1;
                        assert!(holds(&order), "{n} {x} {mask:b}: {order:?}");
                    }
                }
            }
        }
        assert!(done > 10_000 && refused > 10_000, "{done} {refused}");
    }
}
