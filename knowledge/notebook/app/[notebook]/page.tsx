import type { Metadata } from "next";
import { notFound } from "next/navigation";
import { cadernos, getCaderno } from "@/content/cadernos";
import { readFragment } from "@/lib/content";
import Widgets from "@/components/Widgets";

type Props = { params: Promise<{ notebook: string }> };

export const dynamicParams = false;
export function generateStaticParams() {
  return cadernos.map((c) => ({ notebook: c.slug }));
}

export async function generateMetadata({ params }: Props): Promise<Metadata> {
  const c = getCaderno((await params).notebook);
  return c ? { title: c.title, description: c.description } : {};
}

export default async function NotebookPage({ params }: Props) {
  const c = getCaderno((await params).notebook);
  if (!c) notFound();
  const [markers, cover, ...sections] = await Promise.all([
    readFragment("_markers.html"),
    readFragment(c.slug, c.cover),
    ...c.sections.map((s) => readFragment(c.slug, s.file)),
  ]);

  return (
    <>
      {/* marcadores de seta usados pelas figuras SVG */}
      <div dangerouslySetInnerHTML={{ __html: markers }} />
      <div className="shell">
        <nav className="toc" aria-label="Sumário">
          <p>Sumário</p>
          <ol>
            {c.sections.map((s) => (
              <li key={s.id}>
                <a href={`#${s.id}`}><span>{s.num}</span>{s.title}</a>
              </li>
            ))}
          </ol>
        </nav>
        <main>
          <div dangerouslySetInnerHTML={{ __html: cover }} />
          {sections.map((html, i) => (
            <div key={c.sections[i].id} dangerouslySetInnerHTML={{ __html: html }} />
          ))}
        </main>
      </div>
      <Widgets kind={c.widgets} />
    </>
  );
}
