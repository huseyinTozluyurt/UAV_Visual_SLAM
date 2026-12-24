import { Fragment, useRef } from 'react'
import katex from 'katex'
import { equations, figures, references, sections, tables } from './meta.js'

const lists = { fig: figures, tab: tables, eq: equations, sec: sections.map(([id]) => id) }
const names = { fig: 'Figure', tab: 'Table', eq: 'Equation', sec: 'Section' }

function numberOf(kind, id) {
  const index = lists[kind].indexOf(id)
  if (index < 0) throw new Error(`Unknown ${kind} "${id}". Add it to meta.js.`)
  return index + 1
}

const anchor = (kind, id) => (kind === 'sec' ? id : `${kind}-${id}`)

/** Cross-reference, for example <Ref fig="teaser" />. */
export function Ref(props) {
  const [[kind, id]] = Object.entries(props)
  return <a href={`#${anchor(kind, id)}`}>{names[kind]}&nbsp;{numberOf(kind, id)}</a>
}

/** Citation, for example <Cite of="px4 gazebo" />. */
export function Cite({ of }) {
  const keys = Object.keys(references)
  const cited = of.split(' ').map((id) => {
    if (!references[id]) throw new Error(`Unknown reference "${id}". Add it to meta.js.`)
    return [id, keys.indexOf(id) + 1]
  })
  return <span className="cite">[{cited.map(([id, n], i) => (
    <Fragment key={id}>{i > 0 && ', '}<a href={`#ref-${id}`}>{n}</a></Fragment>
  ))}]</span>
}

export const M = ({ children }) => (
  <span dangerouslySetInnerHTML={{ __html: katex.renderToString(children) }} />
)

export function Eq({ id, children }) {
  const html = katex.renderToString(children, { displayMode: true })
  return (
    <div className="equation" id={anchor('eq', id)}>
      <div className="scroll" tabIndex={0} role="group" aria-label={`Equation ${numberOf('eq', id)}`} dangerouslySetInnerHTML={{ __html: html }} />
      <span>({numberOf('eq', id)})</span>
    </div>
  )
}

export function Section({ id, children }) {
  const n = numberOf('sec', id)
  return (
    <section id={id}>
      <h2><span>{n}</span>{sections[n - 1][1]}</h2>
      {children}
    </section>
  )
}

/** An image that opens at full size when it is clicked. */
export function Img({ src, alt, width, height }) {
  const dialog = useRef(null)
  const url = `${import.meta.env.BASE_URL}figures/${src}`
  return (
    <>
      <button type="button" className="zoom" aria-label={`Enlarge: ${alt}`} onClick={() => dialog.current.showModal()}>
        <img src={url} alt={alt} width={width} height={height} loading="lazy" />
      </button>
      <dialog ref={dialog} aria-label={alt} onClick={() => dialog.current.close()}>
        <button type="button">Close</button>
        <div className="full"><img src={url} alt={alt} width={width} height={height} loading="lazy" /></div>
      </dialog>
    </>
  )
}

export function Fig({ id, wide, caption, children }) {
  return (
    <figure id={anchor('fig', id)} className={wide ? 'wide' : undefined}>
      {children}
      <figcaption><b>Figure {numberOf('fig', id)}.</b> {caption}</figcaption>
    </figure>
  )
}

/** Table with numbers aligned right. `strong` marks the row to emphasise. */
export function Table({ id, caption, head, rows, text = 1, strong }) {
  const side = (i) => (i < text ? undefined : 'num')
  return (
    <figure id={anchor('tab', id)} className="table">
      <figcaption><b>Table {numberOf('tab', id)}.</b> {caption}</figcaption>
      <div className="scroll" tabIndex={0} role="group" aria-label={`Table ${numberOf('tab', id)}`}>
        <table>
          <thead><tr>{head.map((h, i) => <th key={i} scope="col" className={side(i)}>{h}</th>)}</tr></thead>
          <tbody>
            {rows.map((row, r) => (
              <tr key={r} className={r === strong ? 'strong' : undefined}>
                {row.map((cell, i) => i === 0
                  ? <th key={i} scope="row">{cell}</th>
                  : <td key={i} className={side(i)}>{cell}</td>)}
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </figure>
  )
}
