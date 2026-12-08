---
id: 002
title: Connect chat widget and fix links
stage: green
date: 2026-12-08
surface: agent
model: claude-sonnet-5-5
feature: 004-rag-chatbot
branch: fix/chatbot-links-auth
user: tahiralatif
command: none
labels: ["chatbot", "nextjs", "auth", "links"]
links:
  spec: null
  ticket: null
  adr: null
  pr: null
files:
 - .github/workflows/deploy-nextjs.yml
 - nextjs/src/app/page.tsx
 - nextjs/src/app/dashboard/page.tsx
 - nextjs/src/components/widget/chat-widget.tsx
 - nextjs/src/lib/auth-client.ts
 - src/ copies of the same four source files
tests:
 - next build of nextjs/ with local fonts
 - browser test of chat widget against a mocked API
---

## Prompt

yrr code push kroo and ye wali ui real hai finall last time ye updates ke the mne or chtbot b add kia thaa

## Response snapshot

Kept the dark UI. Replaced the mock chat reply with a call to the FastAPI /api/v1/chat endpoint, made the auth base URL configurable, and repointed broken textbook links.

## Outcome

- ✅ Impact: chat widget can use a real backend once NEXT_PUBLIC_CHAT_API_URL is set
- 🧪 Tests: build passed; widget success and error paths passed with a mock API
- 📁 Files: listed above
- 🔁 Next prompts: deploy the FastAPI backend, set secrets, fix Vercel project settings
- 🧠 Reflection: the real backend and sign-in were not tested

## Evaluation notes (flywheel)

- Failure modes observed: Vercel deploy on main fails with "Could not retrieve Project Settings"
- Graders run and results (PASS/FAIL): build PASS, mock chat test PASS
- Prompt variant (if applicable): none
- Next experiment (smallest change to try): test the widget against the deployed backend
