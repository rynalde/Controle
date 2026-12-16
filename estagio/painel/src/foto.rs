//! `--foto <arquivo.png> [--foto-em <s>]`: o painel fotografa a própria janela e fecha (documentação, revisão do
//! leiaute). macOS deixa um processo capturar as próprias janelas sem a permissão de gravação de tela.

#[cfg(target_os = "macos")]
mod mac {
    use std::ffi::{CString, c_void};

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub struct CGRect {
        pub x: f64,
        pub y: f64,
        pub w: f64,
        pub h: f64,
    }

    #[link(name = "CoreGraphics", kind = "framework")]
    unsafe extern "C" {
        fn CGWindowListCreateImage(
            r: CGRect,
            opcao: u32,
            janela: u32,
            imagem: u32,
        ) -> *const c_void;
        fn CGImageRelease(img: *const c_void);
    }
    #[link(name = "ImageIO", kind = "framework")]
    unsafe extern "C" {
        fn CGImageDestinationCreateWithURL(
            url: *const c_void,
            tipo: *const c_void,
            n: usize,
            op: *const c_void,
        ) -> *const c_void;
        fn CGImageDestinationAddImage(d: *const c_void, img: *const c_void, prop: *const c_void);
        fn CGImageDestinationFinalize(d: *const c_void) -> bool;
    }
    #[link(name = "CoreFoundation", kind = "framework")]
    unsafe extern "C" {
        fn CFURLCreateFromFileSystemRepresentation(
            a: *const c_void,
            b: *const u8,
            n: isize,
            dir: bool,
        ) -> *const c_void;
        fn CFStringCreateWithCString(a: *const c_void, s: *const i8, cod: u32) -> *const c_void;
        fn CFRelease(p: *const c_void);
    }

    /// Retângulo da tela (pontos, origem no canto de cima) com as janelas deste processo, em PNG.
    pub fn salvar(r: CGRect, arquivo: &str) -> Result<(), String> {
        unsafe {
            // 1 = só as janelas na tela; 8 = resolução máxima (Retina)
            let img = CGWindowListCreateImage(r, 1, 0, 8);
            if img.is_null() {
                return Err("CGWindowListCreateImage devolveu nada".into());
            }
            let url = CFURLCreateFromFileSystemRepresentation(
                std::ptr::null(),
                arquivo.as_ptr(),
                arquivo.len() as isize,
                false,
            );
            let tipo_c = CString::new("public.png").unwrap();
            let tipo = CFStringCreateWithCString(std::ptr::null(), tipo_c.as_ptr(), 0x0800_0100);
            let d = CGImageDestinationCreateWithURL(url, tipo, 1, std::ptr::null());
            let ok = !d.is_null() && {
                CGImageDestinationAddImage(d, img, std::ptr::null());
                CGImageDestinationFinalize(d)
            };
            if !d.is_null() {
                CFRelease(d);
            }
            CFRelease(tipo);
            CFRelease(url);
            CGImageRelease(img);
            if ok {
                Ok(())
            } else {
                Err(format!("não gravei {arquivo}"))
            }
        }
    }
}

/// Fotografa `b` (limites da janela, em pontos) para `arquivo`.
pub fn fotografar(b: gpui::Bounds<gpui::Pixels>, arquivo: &str) -> Result<(), String> {
    #[cfg(target_os = "macos")]
    {
        let p = |v: gpui::Pixels| (v / gpui::px(1.)) as f64;
        let r = mac::CGRect {
            x: p(b.origin.x),
            y: p(b.origin.y),
            w: p(b.size.width),
            h: p(b.size.height),
        };
        mac::salvar(r, arquivo)
    }
    #[cfg(not(target_os = "macos"))]
    {
        let _ = (b, arquivo);
        Err("--foto só no macOS".into())
    }
}
