import Link from "next/link";
import { cadernos } from "@/content/cadernos";

export default function Home() {
  return (
    <main className="home">
      <header className="hero">
        <p className="eyebrow">Material de estudo</p>
        <h1>Cadernos</h1>
        <p className="lede">Cada caderno junta teoria, diagramas e coisas para mexer. Eles crescem junto com o projeto.</p>
      </header>
      <div className="cards">
        {cadernos.map((c) => (
          <Link key={c.slug} href={`/${c.slug}`} className="card">
            <p className="eyebrow">{c.eyebrow}</p>
            <h2>{c.title}</h2>
            <p>{c.description}</p>
          </Link>
        ))}
      </div>
    </main>
  );
}
