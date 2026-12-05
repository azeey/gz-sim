use std::ffi::{CString, c_char, c_void};
use std::sync::Arc;

use crossbeam_channel::{Receiver, Sender, unbounded};

#[repr(C)]
struct ZshimSession {
    _private: [u8; 0],
}
#[repr(C)]
struct ZshimPublisher {
    _private: [u8; 0],
}
#[repr(C)]
struct ZshimSubscriber {
    _private: [u8; 0],
}
#[repr(C)]
struct ZshimQueryable {
    _private: [u8; 0],
}
#[repr(C)]
struct ZshimQueryReplyCtx {
    _private: [u8; 0],
}

type SampleCb = extern "C" fn(data: *const u8, len: usize, is_shm: bool, user_ctx: *mut c_void);
type QueryCb = extern "C" fn(
    req_data: *const u8,
    req_len: usize,
    reply_ctx: *mut ZshimQueryReplyCtx,
    user_ctx: *mut c_void,
);

unsafe extern "C" {
    fn zshim_open(
        endpoint: *const c_char,
        listen_mode: bool,
        shm_pool_bytes: usize,
    ) -> *mut ZshimSession;
    fn zshim_close(s: *mut ZshimSession);
    fn zshim_declare_publisher(
        s: *mut ZshimSession,
        key_expr: *const c_char,
    ) -> *mut ZshimPublisher;
    fn zshim_declare_publisher_ex(
        s: *mut ZshimSession,
        key_expr: *const c_char,
        block_on_congestion: bool,
    ) -> *mut ZshimPublisher;
    fn zshim_publish(
        p: *mut ZshimPublisher,
        data: *const u8,
        len: usize,
        prefer_shm: bool,
    ) -> bool;
    fn zshim_undeclare_publisher(p: *mut ZshimPublisher);
    fn zshim_declare_subscriber(
        s: *mut ZshimSession,
        key_expr: *const c_char,
        cb: SampleCb,
        user_ctx: *mut c_void,
    ) -> *mut ZshimSubscriber;
    fn zshim_undeclare_subscriber(sub: *mut ZshimSubscriber);
    fn zshim_declare_queryable(
        s: *mut ZshimSession,
        key_expr: *const c_char,
        cb: QueryCb,
        user_ctx: *mut c_void,
    ) -> *mut ZshimQueryable;
    fn zshim_query_reply(
        reply_ctx: *mut ZshimQueryReplyCtx,
        data: *const u8,
        len: usize,
        prefer_shm: bool,
    ) -> bool;
    fn zshim_undeclare_queryable(q: *mut ZshimQueryable);
}

#[derive(Debug, Clone)]
pub struct ReceivedSample {
    pub data: Vec<u8>,
    pub is_shm: bool,
}

struct SessionInner {
    raw: *mut ZshimSession,
}

unsafe impl Send for SessionInner {}
unsafe impl Sync for SessionInner {}

impl Drop for SessionInner {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { zshim_close(self.raw) };
            self.raw = std::ptr::null_mut();
        }
    }
}

#[derive(Clone)]
pub struct ZenohSession {
    inner: Arc<SessionInner>,
}

/// Callback invoked synchronously on Zenoh's queryable worker thread.
/// Call `send_reply(bytes, prefer_shm)` zero, one, or multiple times (for chunked replies).
type QueryHandlerFn = Box<dyn Fn(&[u8], &dyn Fn(&[u8], bool)) + Send + Sync>;

impl ZenohSession {
    pub fn open(endpoint: &str, listen_mode: bool, shm_pool_bytes: usize) -> Option<Self> {
        let c_ep = CString::new(endpoint).ok()?;
        let raw = unsafe { zshim_open(c_ep.as_ptr(), listen_mode, shm_pool_bytes) };
        if raw.is_null() {
            return None;
        }
        Some(Self {
            inner: Arc::new(SessionInner { raw }),
        })
    }

    pub fn declare_publisher(&self, key_expr: &str) -> Option<ZenohPublisher> {
        let c_ke = CString::new(key_expr).ok()?;
        let raw = unsafe { zshim_declare_publisher(self.inner.raw, c_ke.as_ptr()) };
        if raw.is_null() {
            return None;
        }
        Some(ZenohPublisher {
            _session: self.inner.clone(),
            raw,
        })
    }

    pub fn declare_publisher_ex(
        &self,
        key_expr: &str,
        block_on_congestion: bool,
    ) -> Option<ZenohPublisher> {
        let c_ke = CString::new(key_expr).ok()?;
        let raw = unsafe {
            zshim_declare_publisher_ex(self.inner.raw, c_ke.as_ptr(), block_on_congestion)
        };
        if raw.is_null() {
            return None;
        }
        Some(ZenohPublisher {
            _session: self.inner.clone(),
            raw,
        })
    }

    pub fn declare_subscriber(
        &self,
        key_expr: &str,
    ) -> Option<(ZenohSubscriber, Receiver<ReceivedSample>)> {
        let c_ke = CString::new(key_expr).ok()?;
        let (tx, rx) = unbounded::<ReceivedSample>();
        let ctx = Box::into_raw(Box::new(tx));
        let raw = unsafe {
            zshim_declare_subscriber(
                self.inner.raw,
                c_ke.as_ptr(),
                sample_trampoline,
                ctx as *mut c_void,
            )
        };
        if raw.is_null() {
            unsafe { drop(Box::from_raw(ctx)) };
            return None;
        }
        Some((
            ZenohSubscriber {
                _session: self.inner.clone(),
                raw,
                ctx,
            },
            rx,
        ))
    }

    /// Declare a subscriber with an additional notification callback invoked on each sample
    /// (useful for waking a sleeping main loop immediately).
    pub fn declare_subscriber_with_wake<W>(
        &self,
        key_expr: &str,
        wake: W,
    ) -> Option<(ZenohWakeSubscriber, Receiver<ReceivedSample>)>
    where
        W: Fn() + Send + Sync + 'static,
    {
        let c_ke = CString::new(key_expr).ok()?;
        let (tx, rx) = unbounded::<ReceivedSample>();
        let ctx = Box::into_raw(Box::new(WakeSubCtx {
            tx,
            wake: Box::new(wake),
        }));
        let raw = unsafe {
            zshim_declare_subscriber(
                self.inner.raw,
                c_ke.as_ptr(),
                wake_sample_trampoline,
                ctx as *mut c_void,
            )
        };
        if raw.is_null() {
            unsafe { drop(Box::from_raw(ctx)) };
            return None;
        }
        Some((
            ZenohWakeSubscriber {
                _session: self.inner.clone(),
                raw,
                ctx,
            },
            rx,
        ))
    }

    /// Declare a Zenoh Queryable (single-reply or multi-reply).
    pub fn declare_queryable<F>(&self, key_expr: &str, handler: F) -> Option<ZenohQueryable>
    where
        F: Fn(&[u8], &dyn Fn(&[u8], bool)) + Send + Sync + 'static,
    {
        let c_ke = CString::new(key_expr).ok()?;
        let boxed: QueryHandlerFn = Box::new(handler);
        let ctx = Box::into_raw(Box::new(boxed));
        let raw = unsafe {
            zshim_declare_queryable(
                self.inner.raw,
                c_ke.as_ptr(),
                query_trampoline,
                ctx as *mut c_void,
            )
        };
        if raw.is_null() {
            unsafe { drop(Box::from_raw(ctx)) };
            return None;
        }
        Some(ZenohQueryable {
            _session: self.inner.clone(),
            raw,
            ctx,
        })
    }
}

struct WakeSubCtx {
    tx: Sender<ReceivedSample>,
    wake: Box<dyn Fn() + Send + Sync>,
}

extern "C" fn sample_trampoline(data: *const u8, len: usize, is_shm: bool, user_ctx: *mut c_void) {
    if data.is_null() || user_ctx.is_null() {
        return;
    }
    let tx = unsafe { &*(user_ctx as *const Sender<ReceivedSample>) };
    let slice = unsafe { std::slice::from_raw_parts(data, len) };
    let _ = tx.send(ReceivedSample {
        data: slice.to_vec(),
        is_shm,
    });
}

extern "C" fn wake_sample_trampoline(
    data: *const u8,
    len: usize,
    is_shm: bool,
    user_ctx: *mut c_void,
) {
    if data.is_null() || user_ctx.is_null() {
        return;
    }
    let ctx = unsafe { &*(user_ctx as *const WakeSubCtx) };
    let slice = unsafe { std::slice::from_raw_parts(data, len) };
    let _ = ctx.tx.send(ReceivedSample {
        data: slice.to_vec(),
        is_shm,
    });
    (ctx.wake)();
}

extern "C" fn query_trampoline(
    req_data: *const u8,
    req_len: usize,
    reply_ctx: *mut ZshimQueryReplyCtx,
    user_ctx: *mut c_void,
) {
    if user_ctx.is_null() || reply_ctx.is_null() {
        return;
    }
    let handler = unsafe { &*(user_ctx as *const QueryHandlerFn) };
    let req_slice = if !req_data.is_null() && req_len > 0 {
        unsafe { std::slice::from_raw_parts(req_data, req_len) }
    } else {
        &[]
    };
    let send_reply = |rep: &[u8], prefer_shm: bool| {
        unsafe {
            zshim_query_reply(reply_ctx, rep.as_ptr(), rep.len(), prefer_shm);
        }
    };
    handler(req_slice, &send_reply);
}

pub struct ZenohPublisher {
    _session: Arc<SessionInner>,
    raw: *mut ZshimPublisher,
}

unsafe impl Send for ZenohPublisher {}
unsafe impl Sync for ZenohPublisher {}

impl ZenohPublisher {
    pub fn publish(&self, data: &[u8], prefer_shm: bool) -> bool {
        unsafe { zshim_publish(self.raw, data.as_ptr(), data.len(), prefer_shm) }
    }
}

impl Drop for ZenohPublisher {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { zshim_undeclare_publisher(self.raw) };
            self.raw = std::ptr::null_mut();
        }
    }
}

pub struct ZenohSubscriber {
    _session: Arc<SessionInner>,
    raw: *mut ZshimSubscriber,
    ctx: *mut Sender<ReceivedSample>,
}

unsafe impl Send for ZenohSubscriber {}
unsafe impl Sync for ZenohSubscriber {}

impl Drop for ZenohSubscriber {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { zshim_undeclare_subscriber(self.raw) };
            self.raw = std::ptr::null_mut();
        }
        if !self.ctx.is_null() {
            unsafe { drop(Box::from_raw(self.ctx)) };
            self.ctx = std::ptr::null_mut();
        }
    }
}

pub struct ZenohWakeSubscriber {
    _session: Arc<SessionInner>,
    raw: *mut ZshimSubscriber,
    ctx: *mut WakeSubCtx,
}

unsafe impl Send for ZenohWakeSubscriber {}
unsafe impl Sync for ZenohWakeSubscriber {}

impl Drop for ZenohWakeSubscriber {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { zshim_undeclare_subscriber(self.raw) };
            self.raw = std::ptr::null_mut();
        }
        if !self.ctx.is_null() {
            unsafe { drop(Box::from_raw(self.ctx)) };
            self.ctx = std::ptr::null_mut();
        }
    }
}

pub struct ZenohQueryable {
    _session: Arc<SessionInner>,
    raw: *mut ZshimQueryable,
    ctx: *mut QueryHandlerFn,
}

unsafe impl Send for ZenohQueryable {}
unsafe impl Sync for ZenohQueryable {}

impl Drop for ZenohQueryable {
    fn drop(&mut self) {
        if !self.raw.is_null() {
            unsafe { zshim_undeclare_queryable(self.raw) };
            self.raw = std::ptr::null_mut();
        }
        if !self.ctx.is_null() {
            unsafe { drop(Box::from_raw(self.ctx)) };
            self.ctx = std::ptr::null_mut();
        }
    }
}
