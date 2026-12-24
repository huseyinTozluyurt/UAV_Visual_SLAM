import { createRoot } from 'react-dom/client'
import '@fontsource-variable/archivo/wdth.css'
import '@fontsource/stix-two-text/400.css'
import '@fontsource/stix-two-text/400-italic.css'
import '@fontsource/stix-two-text/600.css'
import 'katex/dist/katex.min.css'
import './paper.css'
import './site.css'
import Site from './Site.jsx'

createRoot(document.getElementById('root')).render(<Site />)
