// Web Worker to provide an unthrottled timer interval for motion commands.
// Browsers throttle setInterval to >1000ms in inactive tabs, but Web Workers run unthrottled.

let intervalId = null;

self.onmessage = function(e) {
    if (e.data.action === 'start') {
        const intervalMs = e.data.interval || 100;
        if (intervalId) clearInterval(intervalId);
        intervalId = setInterval(() => {
            self.postMessage('tick');
        }, intervalMs);
    } else if (e.data.action === 'stop') {
        if (intervalId) {
            clearInterval(intervalId);
            intervalId = null;
        }
    }
};
