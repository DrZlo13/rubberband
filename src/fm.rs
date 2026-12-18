//! The same floating-point functions on every machine. The platform's own (`f64::sin` and the rest) come from its C
//! library, which differs in the last bits between systems and toolchains (macOS, Windows with GNU or with MSVC), and
//! a route built from them differs with it; these are `libm`'s, musl's functions in Rust, the same everywhere.
//! `f64::sqrt` is exact (IEEE) and `f64::powi` multiplies: both are the same everywhere already.

pub trait Portable {
    fn psin(self) -> f64;
    fn pcos(self) -> f64;
    fn psin_cos(self) -> (f64, f64);
    fn pasin(self) -> f64;
    fn pacos(self) -> f64;
    fn patan2(self, x: f64) -> f64;
    fn phypot(self, y: f64) -> f64;
    fn pexp(self) -> f64;
    fn pln(self) -> f64;
}

impl Portable for f64 {
    fn psin(self) -> f64 {
        libm::sin(self)
    }
    fn pcos(self) -> f64 {
        libm::cos(self)
    }
    fn psin_cos(self) -> (f64, f64) {
        (libm::sin(self), libm::cos(self))
    }
    fn pasin(self) -> f64 {
        libm::asin(self)
    }
    fn pacos(self) -> f64 {
        libm::acos(self)
    }
    fn patan2(self, x: f64) -> f64 {
        libm::atan2(self, x)
    }
    fn phypot(self, y: f64) -> f64 {
        libm::hypot(self, y)
    }
    fn pexp(self) -> f64 {
        libm::exp(self)
    }
    fn pln(self) -> f64 {
        libm::log(self)
    }
}
