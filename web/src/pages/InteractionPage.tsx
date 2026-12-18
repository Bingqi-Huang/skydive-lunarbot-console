import React, { useEffect, useRef, useState } from "react";
import { KV, Panel } from "../components/ui";

interface VoiceStatus {
  asr: { engine: string; status: string };
  llm: { engine: string; status: string };
  tts: { engine: string; status: string };
  tools: { name: string; description: string; parameters: Record<string, string> }[];
}

interface ChatMessage {
  role: "user" | "bot";
  text: string;
  tool?: string | null;
}

const EXAMPLES = ["记住前方是茶水间", "前往茶水间", "急停"];

export const InteractionPage: React.FC = () => {
  const [status, setStatus] = useState<VoiceStatus | null>(null);
  const [input, setInput] = useState("");
  const [messages, setMessages] = useState<ChatMessage[]>([
    {
      role: "bot",
      text: "这里预留给本地语音与大模型。当前可以用文字模拟语音指令，验证工具调用链路。",
    },
  ]);
  const logRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    void fetch("/api/voice/status")
      .then((r) => r.json())
      .then(setStatus)
      .catch(() => {});
  }, []);

  useEffect(() => {
    logRef.current?.scrollTo({ top: logRef.current.scrollHeight, behavior: "smooth" });
  }, [messages]);

  const submit = async (text: string) => {
    const t = text.trim();
    if (!t) return;
    setMessages((prev) => [...prev, { role: "user", text: t }]);
    setInput("");
    try {
      const resp = await fetch("/api/voice/simulate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ text: t }),
      });
      const data = await resp.json();
      setMessages((prev) => [...prev, { role: "bot", text: data.reply, tool: data.tool_called }]);
    } catch (err) {
      setMessages((prev) => [...prev, { role: "bot", text: `调用失败：${String(err)}` }]);
    }
  };

  return (
    <div className="layout layout-interact">
      <Panel title="对话" extra={<span>文字模拟语音输入</span>} fill>
        <div className="chat-log" ref={logRef}>
          {messages.map((m, i) => (
            <div key={i} className={`bubble ${m.role}`}>
              {m.tool && <span className="bubble-tool">tool · {m.tool}</span>}
              {m.text}
            </div>
          ))}
        </div>
        <div className="chip-list">
          {EXAMPLES.map((ex) => (
            <button key={ex} type="button" className="btn btn-sm btn-soft" onClick={() => void submit(ex)}>
              {ex}
            </button>
          ))}
        </div>
        <form
          className="chat-form"
          onSubmit={(e) => {
            e.preventDefault();
            void submit(input);
          }}
        >
          <input
            type="text"
            className="input"
            placeholder="输入指令，例如：记住前方是茶水间"
            value={input}
            onChange={(e) => setInput(e.target.value)}
          />
          <button type="submit" className="btn btn-primary">
            发送
          </button>
        </form>
      </Panel>

      <aside className="column sidebar">
        <Panel title="本地模型" extra={<span>预留</span>}>
          <div className="kv-list">
            <KV label="语音识别" value={status?.asr.engine ?? "—"} />
            <KV label="大模型" value={status?.llm.engine ?? "—"} />
            <KV label="语音合成" value={status?.tts.engine ?? "—"} />
          </div>
        </Panel>

        <Panel title="机器人工具" extra={<span>{status?.tools.length ?? 0}</span>} fill scroll>
          <div className="tool-list">
            {(status?.tools ?? []).map((t) => (
              <div key={t.name} className="tool-item">
                <code>{t.name}</code>
                <span>{t.description}</span>
              </div>
            ))}
          </div>
        </Panel>
      </aside>
    </div>
  );
};
