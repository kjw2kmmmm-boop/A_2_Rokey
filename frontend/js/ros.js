// rosbridge 연결 관리: 자동 재연결, 재연결 시 재구독, 서비스 호출 타임아웃.
/* global ROSLIB */

export class RosClient extends EventTarget {
  constructor(url, reconnectMs) {
    super();
    this.url = url;
    this.reconnectMs = reconnectMs;
    this.ros = null;
    this.connected = false;
    this.subs = []; // { name, type, cb, topic }
    this.reconnectTimer = null;
  }

  connect() {
    if (typeof ROSLIB === 'undefined') {
      this._setStatus(false, 'roslib 로드 실패 (인터넷 연결 또는 CDN 확인)');
      return;
    }
    clearTimeout(this.reconnectTimer);
    const ros = new ROSLIB.Ros({ url: this.url });
    this.ros = ros;

    ros.on('connection', () => {
      if (ros !== this.ros) return;
      this._setStatus(true, `연결됨 (${this.url})`);
      this.subs.forEach((s) => this._attach(s)); // 재연결이면 다시 구독
    });
    ros.on('error', () => {}); // error 다음에 close 가 오므로 close 에서 처리
    ros.on('close', () => {
      if (ros !== this.ros) return;
      this.subs.forEach((s) => (s.topic = null));
      this._setStatus(false, `연결 끊김 — ${this.reconnectMs / 1000}초 후 재연결`);
      this.reconnectTimer = setTimeout(() => this.connect(), this.reconnectMs);
    });
  }

  /** 토픽 구독. 연결 전이어도 등록해 두면 연결될 때 구독한다. */
  subscribe(name, type, cb) {
    const s = { name, type, cb, topic: null };
    this.subs.push(s);
    if (this.connected) this._attach(s);
  }

  _attach(s) {
    s.topic = new ROSLIB.Topic({ ros: this.ros, name: s.name, messageType: s.type, throttle_rate: 100 });
    s.topic.subscribe((msg) => {
      try {
        s.cb(msg);
      } catch (e) {
        console.error(`[${s.name}] 처리 중 오류`, e); // 한 토픽 오류가 화면 전체를 멈추지 않게
      }
    });
  }

  /** 토픽 발행. 연결된 상태일 때만 전송한다. */
  publish(name, type, payload) {
    if (!this.connected) return;
    const topic = new ROSLIB.Topic({ ros: this.ros, name, messageType: type });
    topic.publish(new ROSLIB.Message(payload));
  }

  /** 서비스 호출. 연결 안 됨 / 실패 / 타임아웃이면 reject */
  callService(name, type, request, timeoutMs) {
    return new Promise((resolve, reject) => {
      if (!this.connected) return reject(new Error('rosbridge 에 연결되어 있지 않습니다'));
      let done = false;
      const timer = setTimeout(() => {
        if (done) return;
        done = true;
        reject(new Error(`응답 시간 초과 (${timeoutMs / 1000}초): ${name}`));
      }, timeoutMs);
      const srv = new ROSLIB.Service({ ros: this.ros, name, serviceType: type });
      srv.callService(
        request,
        (res) => {
          if (done) return;
          done = true;
          clearTimeout(timer);
          resolve(res);
        },
        (err) => {
          if (done) return;
          done = true;
          clearTimeout(timer);
          reject(new Error(`서비스 오류: ${err}`));
        },
      );
    });
  }

  _setStatus(connected, text) {
    this.connected = connected;
    this.dispatchEvent(new CustomEvent('status', { detail: { connected, text } }));
  }
}
