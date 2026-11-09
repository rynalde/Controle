import type { Metadata } from "next";
import Link from "next/link";
import "katex/dist/katex.min.css";
import "./globals.css";
import "./notebook.css";
import "./app.css";
import ThemeToggle from "@/components/ThemeToggle";

export const metadata: Metadata = {
  title: { default: "Cadernos de Estudo", template: "%s · Cadernos" },
  description: "Cadernos de estudo de controle: levitador pneumático e controle de formação.",
};

export default function RootLayout({ children }: Readonly<{ children: React.ReactNode }>) {
  return (
    <html lang="pt-BR" suppressHydrationWarning>
      <head>
        <link rel="preconnect" href="https://fonts.googleapis.com" />
        <link rel="preconnect" href="https://fonts.gstatic.com" crossOrigin="" />
        {/* eslint-disable-next-line @next/next/no-page-custom-font */}
        <link
          rel="stylesheet"
          href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600&family=JetBrains+Mono:wght@400;500&family=Source+Serif+4:ital,opsz,wght@0,8..60,500;1,8..60,400&display=swap"
        />
      </head>
      <body>
        <div className="topbar">
          <Link href="/">← todos os cadernos</Link>
          <ThemeToggle />
        </div>
        {children}
      </body>
    </html>
  );
}
