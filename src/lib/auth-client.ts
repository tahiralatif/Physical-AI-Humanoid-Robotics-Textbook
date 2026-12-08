import { createAuthClient } from "better-auth/react";

export const authClient = createAuthClient({
    // Unset means "same origin as the page"
    baseURL: process.env.NEXT_PUBLIC_BETTER_AUTH_URL || undefined,
});
