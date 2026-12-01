import { NAV_ITEMS, type PageKey } from "../app/navigation";
import { Icon } from "../components/Icon";

export function Sidebar({
  active,
  onSelect,
  open,
  onClose,
}: {
  active: PageKey;
  onSelect: (page: PageKey) => void;
  open: boolean;
  onClose: () => void;
}) {
  return (
    <>
      <div
        className={`sidebar-scrim ${open ? "is-visible" : ""}`}
        onClick={onClose}
        aria-hidden="true"
      />
      <aside
        className={`sidebar ${open ? "is-open" : ""}`}
        aria-label="Main navigation"
        id="main-navigation"
      >
        <div className="brand">
          <span className="brand-mark" aria-hidden="true">
            <Icon name="robot" size={18} />
          </span>
          <span className="brand-copy">
            <strong>Mecanum AGV</strong>
            <small>Control room</small>
          </span>
          <button
            type="button"
            className="icon-button sidebar-close"
            onClick={onClose}
            aria-label="Close navigation"
          >
            <Icon name="close" size={16} />
          </button>
        </div>
        <nav className="side-nav">
          {NAV_ITEMS.map((item) => (
            <button
              type="button"
              key={item.key}
              className={`nav-item ${active === item.key ? "is-active" : ""}`}
              onClick={() => {
                onSelect(item.key);
                onClose();
              }}
              aria-current={active === item.key ? "page" : undefined}
            >
              <Icon name={item.icon} size={16} />
              <span>{item.label}</span>
            </button>
          ))}
        </nav>
      </aside>
    </>
  );
}
